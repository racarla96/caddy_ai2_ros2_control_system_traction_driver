#pragma once

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "caddy_ai2_ros2_common/socket_can_interface.hpp"
#include "caddy_ai2_ros2_control_system_traction_driver/traction_driver.hpp"

namespace caddy_ai2_ros2_control_system_traction_driver
{

// ============================================================================
// SystemTractionHardware: hardware interface ros2_control de la tracción (Curtis)
//
// Alternativa a TractionDriverController para poder encadenar la tracción con
// controladores estándar (bicycle_steering_controller) en el MISMO
// controller_manager que la dirección.
//
// Joint (uno): velocidad angular de la rueda trasera equivalente [rad/s]
//   command: velocity   → v [m/s] = cmd * wheel_radius → throttle 0x226
//   state:   velocity   ← velocidad del Curtis (0x2A6) / wheel_radius
//            position   ← integral de la velocidad (odometría con position_feedback)
// GPIO "traction_status" (solo estado): interlock, on_fault, mode_auto,
//   mode_manual, fault_code, battery_voltage, motor_rpm, current_rms.
//
// Seguridad: un comando NaN (controlador inactivo o sin referencia) → 0;
// la consigna se limita a ±max_velocity_mps. El Interlock del PLC sigue
// siendo el que permite o no el movimiento en el Curtis.
// ============================================================================
class SystemTractionHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SystemTractionHardware)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  std::vector<hardware_interface::StateInterface>   export_state_interfaces()   override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void send_throttle(double velocity_mps);
  void send_reset(const char * why);

  // Parámetros
  std::string can_interface_name_;
  double wheel_radius_ = 0.235;      // m
  double max_velocity_mps_ = 1.0;    // límite de la consigna
  double velocity_sign_ = 1.0;       // +1 / -1 si el sentido sale invertido
  int    reset_wait_s_ = 5;          // espera tras el reset del Curtis
  int    write_every_n_ = 2;         // enviar 0x226 cada N ciclos (50 Hz / 2 = 25 Hz)
  int    write_counter_ = 0;

  // Reset automático del Curtis (fallo enclavado que solo borra la trama de reset):
  //  - en cada flanco de subida del Interlock (el PLC vuelve a dar marcha);
  //  - tras ver el bit de fallo, en cuanto la consigna vuelve a 0.
  // Mientras dura el reset (reset_wait_s) no se envía consigna.
  int    last_interlock_ = -1;       // -1 = aún sin lectura tras activar
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  bool   fault_pending_ = false;
  double reset_until_s_ = 0.0;       // tiempo monotónico (s) hasta el que se espera

  std::unique_ptr<SocketCANInterface> can_;
  std::unique_ptr<TractionDriver> driver_;

  // Joint
  double cmd_velocity_ = 0.0;        // rad/s
  double state_velocity_ = 0.0;      // rad/s
  double state_position_ = 0.0;      // rad

  // GPIO de estado
  enum Status : size_t {
    INTERLOCK = 0, ON_FAULT, MODE_AUTO, MODE_MANUAL, FAULT_CODE,
    BATTERY_VOLTAGE, MOTOR_RPM, CURRENT_RMS, STATUS_COUNT
  };
  static constexpr const char * STATUS_NAMES[STATUS_COUNT] = {
    "interlock", "on_fault", "mode_auto", "mode_manual", "fault_code",
    "battery_voltage", "motor_rpm", "current_rms"};
  double status_[STATUS_COUNT] = {0.0};
  std::string gpio_name_ = "traction_status";

  // Para registrar cambios de interlock / modo / fallo
  int last_logged_flags_ = -1;
};

}  // namespace caddy_ai2_ros2_control_system_traction_driver
