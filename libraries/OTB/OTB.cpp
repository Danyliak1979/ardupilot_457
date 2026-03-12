#include "OTB.h"
#include <AP_CANManager/AP_CANManager.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>


extern const AP_HAL::HAL& hal;

bool OTB::init(uint8_t port)
{
    if (port > 2)
    {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "OTB: hal.can[%u] not exists", can_port);
        return false;
    }

    can_port = port;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "OTB: checking hal.can[%u]", can_port);

    if (hal.can[can_port] == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "OTB: hal.can is nullptr!");
        active_otb = false;
        return false;
    }
    // CAN busses are exposed as hal.can[0], hal.can[1], ...
    iface = hal.can[can_port];

    if (iface == nullptr) {
        active_otb = false;
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "OTB: hal.can[%u] is nullptr", can_port);
        return false;
    }

    if (!iface->is_initialized()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "OTB: CAN%u exists but not initialized", can_port);
        active_otb = false;
        return false;
    }
    // bitrate etc. are already configured by AP_CANManager from params
    active_otb = true;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "OTB: init OK on CAN%u", can_port);
    return true;
}


void OTB::update()
{
    if (!active_otb || iface == nullptr) {
        return;
    }   
    if (!iface->is_initialized()) {
        active_otb = false;
        return;
    }


    AP_HAL::CANFrame frame;
    uint64_t ts = 0;
    AP_HAL::CANIface::CanIOFlags flags = AP_HAL::CANIface::CanIOFlags(0);

    // receive() returns:
    //   1  -> got a frame
    //   0  -> no frame
    //  <0  -> error
    while (iface->receive(frame, ts, flags) == 1) {

        uint32_t id = frame.id & AP_HAL::CANFrame::MaskExtID;
        if (id == CAN_ID_STATUS && frame.dlc >= 8) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "OTB: received 0x%08X", (unsigned)id);
            state_enum = frame.data[0];
            countdown = (uint16_t(frame.data[1]) << 8) | frame.data[2];
            uint8_t cnt_l    = frame.data[1];
            uint8_t cnt_h    = frame.data[2];
            destifuze_status = frame.data[4];
            gps_status       = frame.data[5];
            io_status        = frame.data[6];
            fuze_status      = frame.data[7];
            countdown = (static_cast<uint16_t>(cnt_h) << 8) | cnt_l;
            update_rbp_status();
            return;
        }
    }
}

void OTB::update_rbp_status()
{
    // Check ARM_EN Status (bit 0 в IO Status)
    bool arm_enabled = is_arm_enabled();

    if (arm_enabled != _arm_status_prev) {
        _arm_status_prev = arm_enabled;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "OTB: ARM_EN changed to %s",
                      arm_enabled ? "ARMED" : "DISARMED");
    }

    // Find DST_RBP_STATUS parameter
    enum ap_var_type ptype;
    AP_Int8 *rbp_status = (AP_Int8 *)AP_Param::find("DST_RBP_STATUS", &ptype);
    if (rbp_status == nullptr) {
        // GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "OTB: DST_RBP_STATUS = nullptr");
        return;
    }

    int8_t current_value = rbp_status->get();
    int8_t new_value;

    if (arm_enabled) {
        // Set bit -> 1
        new_value = current_value | RBP_STATUS_ARM_BIT;
    } else {
        // Set bit -> 0
        new_value = current_value & ~RBP_STATUS_ARM_BIT;
    }

    // Update value if changed
    if (new_value != current_value) {
        rbp_status->set(new_value);
        GCS_SEND_TEXT(MAV_SEVERITY_DEBUG, "OTB: DST_RBP_STATUS = 0x%02X", (uint8_t)rbp_status->get());
    }
}

void OTB::send_command(uint8_t cmd)
{
    if (!active_otb || iface == nullptr) {
        return;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "OTB: send_command :0x%X\n", cmd);

    AP_HAL::CANFrame frame;
    frame.id  = CAN_ID_COMMAND  | AP_HAL::CANFrame::FlagEFF;
    frame.data[0] = cmd;
    frame.dlc = 1;

    const uint64_t deadline = AP_HAL::micros64() + 2000; // 2 ms timeout

    // flags = 0 for a normal locally-originated frame
    iface->send(frame, deadline, AP_HAL::CANIface::CanIOFlags(0));
}


void OTB::set_timer(uint16_t seconds)
{
    timer_value = seconds;
}

uint16_t OTB::get_timer() const
{
    return timer_value;
}
