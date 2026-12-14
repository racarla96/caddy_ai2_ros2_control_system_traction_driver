#include "caddy_ai2_ros2_control_system_traction_driver/system_traction_hardware.hpp"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <limits>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace caddy_ai2_ros2_control_system_traction_driver
{

namespace
{
// Escala del throttle del Curtis: mismas constantes que TractionDriverController
// (mantener sincronizadas). SHRT_MAX = velocidad máxima del motor.
constexpr double MAX_RPM          = 4300.0;
constexpr double GEAR_RATIO       = 16.0;
constexpr double WHEEL_DIAMETER_M = 0.5;
constexpr double MAX_V_MPS = (M_PI * WHEEL_DIAMETER_M) * ((MAX_RPM / 60.0) / GEAR_RATIO);

rclcpp::Logger logger() { return rclcpp::get_logger("SystemTractionHardware"); }

double now_s()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string param_str(const hardware_interface::HardwareInfo & info, const std::string & key,
                      const std::string & def)
{
  auto it = info.hardware_parameters.find(key);
  return it != info.hardware_parameters.end() ? it->second : def;
}

double param_double(const hardware_interface::HardwareInfo & info, const std::string & key,
                    double def)
{
  auto it = info.hardware_parameters.find(key);
  return it != info.hardware_parameters.end() ? std::stod(it->second) : def;
}
}  // namespace

hardware_interface::CallbackReturn SystemTractionHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != 1) {
    RCLCPP_FATAL(logger(), "Se espera exactamente 1 joint de tracción, hay %zu",
                 info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!info_.gpios.empty()) {
    gpio_name_ = info_.gpios[0].name;
  }

  can_interface_name_ = param_str(info_, "can_interface_name", "can_trac_drv");
  wheel_radius_       = param_double(info_, "wheel_radius", 0.235);
  max_velocity_mps_   = param_double(info_, "max_velocity_mps", 1.0);
  velocity_sign_      = param_double(info_, "velocity_sign", 1.0) < 0.0 ? -1.0 : 1.0;
  reset_wait_s_       = static_cast<int>(param_double(info_, "reset_wait_s", 5.0));
  // El TractionDriverController que se probó en el coche enviaba la consigna a 25 Hz
  // (CM 100 Hz, write_multiplicity 4); con el CM a 50 Hz → cada 2 ciclos.
  write_every_n_      = std::max(1, static_cast<int>(param_double(info_, "write_every_n_cycles", 2.0)));

  if (wheel_radius_ <= 0.0 || max_velocity_mps_ <= 0.0) {
    RCLCPP_FATAL(logger(), "wheel_radius y max_velocity_mps deben ser > 0");
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger(),
    "on_init OK — CAN:%s  joint:%s  r=%.3f m  límite ±%.2f m/s  signo %+.0f  "
    "(fondo de escala throttle %.2f m/s)  0x226 cada %d ciclos",
    can_interface_name_.c_str(), info_.joints[0].name.c_str(), wheel_radius_,
    max_velocity_mps_, velocity_sign_, MAX_V_MPS, write_every_n_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
SystemTractionHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> si;
  const auto & joint = info_.joints[0].name;
  si.emplace_back(joint, hardware_interface::HW_IF_VELOCITY, &state_velocity_);
  si.emplace_back(joint, hardware_interface::HW_IF_POSITION, &state_position_);
  for (size_t i = 0; i < STATUS_COUNT; ++i) {
    si.emplace_back(gpio_name_, STATUS_NAMES[i], &status_[i]);
  }
  return si;
}

std::vector<hardware_interface::CommandInterface>
SystemTractionHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> ci;
  ci.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &cmd_velocity_);
  return ci;
}

hardware_interface::CallbackReturn SystemTractionHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  can_ = std::make_unique<SocketCANInterface>(can_interface_name_);
  driver_ = std::make_unique<TractionDriver>();
  if (!can_->init()) {
    RCLCPP_FATAL(logger(), "No se pudo abrir el CAN '%s'", can_interface_name_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  cmd_velocity_ = 0.0;
  state_velocity_ = 0.0;
  last_logged_flags_ = -1;

  // Reset del Curtis y espera (igual que TractionDriverController).
  struct can_frame reset_frame{};
  driver_->create_0x226_frame(&reset_frame, 0, /*reset=*/true);
  can_->write(reset_frame);
  RCLCPP_INFO(logger(), "Reset enviado al Curtis, esperando %d s...", reset_wait_s_);
  std::this_thread::sleep_for(std::chrono::seconds(reset_wait_s_));

  send_throttle(0.0);
  last_interlock_ = -1;
  fault_pending_ = false;
  reset_until_s_ = 0.0;
  RCLCPP_INFO(logger(), "Tracción activa");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SystemTractionHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (can_ && driver_) {
    send_throttle(0.0);
  }
  cmd_velocity_ = 0.0;
  RCLCPP_INFO(logger(), "Tracción desactivada (throttle 0)");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type SystemTractionHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!can_ || !driver_) {
    return hardware_interface::return_type::OK;
  }

  std::vector<struct can_frame> frames;
  if (can_->read(frames, 0) > 0) {  // no bloqueante
    driver_->process_frames(frames);
  }

  // Velocidad del vehículo (m/s, del Curtis) → velocidad angular de rueda
  state_velocity_ = velocity_sign_ * driver_->get_speed() / wheel_radius_;
  state_position_ += state_velocity_ * period.seconds();

  status_[INTERLOCK]       = driver_->get_interlock() ? 1.0 : 0.0;
  status_[ON_FAULT]        = driver_->get_on_fault() ? 1.0 : 0.0;
  status_[MODE_AUTO]       = driver_->get_mode_auto() ? 1.0 : 0.0;
  status_[MODE_MANUAL]     = driver_->get_mode_manual() ? 1.0 : 0.0;
  status_[FAULT_CODE]      = static_cast<double>(driver_->get_fault_code());
  status_[BATTERY_VOLTAGE] = driver_->get_keyswitch_voltage();
  status_[MOTOR_RPM]       = driver_->get_motor_rpm();
  status_[CURRENT_RMS]     = driver_->get_current_rms();

  // Reset automático del Curtis
  // (la primera lectura tras activar solo fija el estado: on_activate ya resetea)
  const int interlock = driver_->get_interlock() ? 1 : 0;
  if (last_interlock_ == 0 && interlock == 1) {
    send_reset("flanco de subida del Interlock");
  }
  if (driver_->get_last_update_0x227_frame() > 0) {
    last_interlock_ = interlock;
  }
  // Durante el propio reset el bit de fallo no cuenta
  if (driver_->get_on_fault() && now_s() >= reset_until_s_) {
    fault_pending_ = true;
  }

  // Registrar solo los cambios de interlock / modo / fallo
  const int flags = (driver_->get_interlock() ? 1 : 0) | (driver_->get_on_fault() ? 2 : 0) |
                    (driver_->get_mode_auto() ? 4 : 0) | (driver_->get_mode_manual() ? 8 : 0) |
                    (static_cast<int>(driver_->get_fault_code()) << 4);
  if (flags != last_logged_flags_) {
    last_logged_flags_ = flags;
    RCLCPP_INFO(logger(), "Curtis: interlock=%d auto=%d manual=%d fallo=%d código=%d",
                driver_->get_interlock(), driver_->get_mode_auto(), driver_->get_mode_manual(),
                driver_->get_on_fault(), driver_->get_fault_code());
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SystemTractionHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!can_ || !driver_) {
    return hardware_interface::return_type::OK;
  }
  if (++write_counter_ < write_every_n_) {
    return hardware_interface::return_type::OK;
  }
  write_counter_ = 0;
  // NaN = sin controlador / sin referencia → parar
  const double v = std::isfinite(cmd_velocity_) ? cmd_velocity_ * wheel_radius_ : 0.0;

  if (now_s() < reset_until_s_) {
    return hardware_interface::return_type::OK;  // Curtis reiniciándose: sin consigna
  }
  if (fault_pending_) {
    if (std::abs(v) < 1e-6) {
      send_reset("fallo del Curtis con la consigna ya a 0");
      return hardware_interface::return_type::OK;
    }
    // Con fallo no se insiste con acelerador: 0 hasta que la referencia baje a 0
    RCLCPP_WARN_THROTTLE(logger(), steady_clock_, 2000,
      "Curtis en fallo (código %d): consigna forzada a 0. Deja la referencia a 0 para "
      "resetearlo.", driver_->get_fault_code());
    send_throttle(0.0);
    return hardware_interface::return_type::OK;
  }
  send_throttle(velocity_sign_ * v);
  return hardware_interface::return_type::OK;
}

void SystemTractionHardware::send_reset(const char * why)
{
  struct can_frame reset_frame{};
  driver_->create_0x226_frame(&reset_frame, 0, /*reset=*/true);
  can_->write(reset_frame);
  fault_pending_ = false;
  reset_until_s_ = now_s() + static_cast<double>(reset_wait_s_);
  RCLCPP_WARN(logger(), "Reset del Curtis (%s): sin consigna durante %d s", why, reset_wait_s_);
}

void SystemTractionHardware::send_throttle(double velocity_mps)
{
  const double v = std::clamp(velocity_mps, -max_velocity_mps_, max_velocity_mps_);
  int throttle = static_cast<int>(std::round(v / MAX_V_MPS * static_cast<double>(SHRT_MAX)));
  throttle = std::clamp(throttle, -SHRT_MAX, SHRT_MAX);
  struct can_frame frame{};
  driver_->create_0x226_frame(&frame, throttle, /*reset=*/false);
  can_->write(frame);
}

}  // namespace caddy_ai2_ros2_control_system_traction_driver

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  caddy_ai2_ros2_control_system_traction_driver::SystemTractionHardware,
  hardware_interface::SystemInterface)
