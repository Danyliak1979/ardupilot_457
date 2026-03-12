#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/CANIface.h>

extern const AP_HAL::HAL& hal;

class OTB {
public:
    bool init(uint8_t can_port);
    void update();
    void send_command(uint8_t cmd);
    void set_timer(uint16_t seconds);
    uint16_t get_timer() const;

    bool is_initialized() const { return active_otb; }

    void arm()    { send_command(CMD_ARM); }
    void disarm() { send_command(CMD_DISARM); }
    void fire()   { send_command(CMD_FIRE); }
    void bleed()  { send_command(CMD_BLEED); }

    uint8_t get_state_enum() const { return state_enum; }
    uint16_t get_countdown() const { return countdown; }
    uint8_t get_fuze_status() const { return fuze_status; }
    uint8_t get_io_status() const { return io_status; }
    uint8_t get_gps_status() const { return gps_status; }
    uint8_t get_destifuze_status() const { return destifuze_status; }

    // IO Status bits
    bool is_arm_enabled() const { return (io_status & IO_STATUS_ARM_EN) != 0; }
    bool is_fire_status() const { return (io_status & IO_STATUS_FIRE) != 0; }
    bool is_uv_status() const { return (io_status & IO_STATUS_UV) != 0; }
    bool is_sep_status() const { return (io_status & IO_STATUS_SEP) != 0; }
    bool is_pwm_arm_status() const { return (io_status & IO_STATUS_PWM_ARM) != 0; }

    OTB() = default;
    ~OTB() = default;
private:
    bool active_otb = false;
    AP_HAL::CANIface *iface = nullptr;
   
    uint8_t can_port = 0;
    uint16_t timer_value = 0;

    static constexpr uint32_t CAN_ID_STATUS  = 0x0DE5F002;
    static constexpr uint32_t CAN_ID_COMMAND = 0x0DE5F004;

    // Commands bitfield (Byte 0 of Command message)
    static constexpr uint8_t CMD_ARM    = (1 << 0);  // Bit 0: Arm
    static constexpr uint8_t CMD_FIRE   = (1 << 1);  // Bit 1: Fire
    static constexpr uint8_t CMD_DISARM = (1 << 6);  // Bit 6: Disarm
    static constexpr uint8_t CMD_BLEED  = (1 << 7);  // Bit 7: Bleed

    // IO Status bitfield (Byte 6 of Status message)
    static constexpr uint8_t IO_STATUS_ARM_EN   = (1 << 0);  // Bit 0: ARM_EN Status
    static constexpr uint8_t IO_STATUS_FIRE     = (1 << 1);  // Bit 1: FIRE Status
    static constexpr uint8_t IO_STATUS_UV       = (1 << 2);  // Bit 2: UV Status
    static constexpr uint8_t IO_STATUS_SEP      = (1 << 3);  // Bit 3: SEP Status
    static constexpr uint8_t IO_STATUS_PWM_ARM  = (1 << 4);  // Bit 4: PWM ARM Status

    static constexpr uint8_t RBP_STATUS_ARM_BIT = (1 << 1);  // Bit 1: ARM status from fuze

    // Data from Status frame (0xDE5F002)
    // Byte 0: State enum
    // Byte 1: Countdown L
    // Byte 2: Countdown H
    // Byte 3: n/a
    // Byte 4: Destifuze Status
    // Byte 5: GPS Status
    // Byte 6: IO Status
    // Byte 7: Fuze Status
    uint8_t state_enum = 0;
    uint16_t countdown = 0;
    uint8_t destifuze_status = 0;
    uint8_t gps_status = 0;
    uint8_t io_status = 0;
    uint8_t fuze_status = 0;
    bool _arm_status_prev = false;

    void update_rbp_status();
};
