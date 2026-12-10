#pragma once

#include "opendbc/safety/declarations.h"

#define VOLVO_GET_BYTE(msg, b) ((msg)->data[(b)])

// Diagnostic messages
#define MSG_DIAG_CEM 0x726
#define MSG_DIAG_PSCM 0x730
#define MSG_DIAG_FSM 0x764
#define MSG_DIAG_CVM 0x793
#define MSG_DIAG_BROADCAST 0x7df

// Platform C1 message IDs
#define MSG_BTNS_VOLVO_C1 0x10       // Steering wheel buttons
#define MSG_FSM0_VOLVO_C1 0x30       // ACC status message
#define MSG_FSM1_VOLVO_C1 0xd0       // LKA steering message
#define MSG_FSM2_VOLVO_C1 0x160
#define MSG_FSM3_VOLVO_C1 0x270
#define MSG_FSM4_VOLVO_C1 0x280
#define MSG_FSM5_VOLVO_C1 0x355
#define MSG_PSCM0_VOLVO_C1 0xe0
#define MSG_PSCM1_VOLVO_C1 0x125     // Steering angle
#define MSG_ACC_PEDAL_VOLVO_C1 0x55  // Gas pedal
#define MSG_SPEED_VOLVO_C1 0x130     // Speed signal

// Platform EUCD message IDs
#define MSG_FSM0_VOLVO_V60 0x51      // ACC status message
#define MSG_FSM1_VOLVO_V60 0x260
#define MSG_FSM2_VOLVO_V60 0x262     // LKA steering message
#define MSG_FSM3_VOLVO_V60 0x270
#define MSG_FSM4_VOLVO_V60 0x31a
#define MSG_FSM5_VOLVO_V60 0x3fd
#define MSG_PSCM1_VOLVO_V60 0x246    // Steering angle
#define MSG_ACC_PEDAL_VOLVO_V60 0x20 // Gas pedal
#define MSG_BTNS_VOLVO_V60 0x127     // Steering wheel buttons
#define MSG_SPEED_VOLVO_V60 0x148    // Vehicle speed

// One safety model for both platforms; the param picks C1 (V40), otherwise EUCD (V60)
#define VOLVO_PARAM_C1 1U

static bool volvo_forward_camera = false;
static bool volvo_c1 = false;

static void volvo_rx_hook(const CANPacket_t *to_push) {
  int bus = to_push->bus;
  int addr = to_push->addr;

  // Platform C1 RX checks
  if ((addr == MSG_FSM0_VOLVO_C1) && (bus == 2)) {
    volvo_forward_camera = true;
    bool cruise_engaged = (VOLVO_GET_BYTE(to_push, 7) & 0x04U) != 0U;
    pcm_cruise_check(cruise_engaged);
    // ACCStatusOnOff: ACC main switch, lets MADS engage lateral without ACC
    acc_main_on = (VOLVO_GET_BYTE(to_push, 7) & 0x02U) != 0U;
  }

  if ((addr == MSG_PSCM1_VOLVO_C1) && (bus == 0)) {
    int angle_meas_new = ((VOLVO_GET_BYTE(to_push, 5) << 8) | VOLVO_GET_BYTE(to_push, 6)) - 32768U;
    update_sample(&angle_meas, angle_meas_new);
  }

  if ((addr == MSG_SPEED_VOLVO_C1) && (bus == 0)) {
    float speed_kph = ((VOLVO_GET_BYTE(to_push, 3) << 8) | VOLVO_GET_BYTE(to_push, 4)) * 0.01f;
    vehicle_moving = speed_kph > 0.1f;
    UPDATE_VEHICLE_SPEED(speed_kph / 3.6f);
  }

  if ((addr == MSG_ACC_PEDAL_VOLVO_C1) && (bus == 0)) {
    // only report the pedal: like every other car, pressing gas must not end controls (openpilot keeps lateral
    // and just pauses longitudinal); ending them here caused controlsMismatch on every gas press while engaged
    int acc_ped_val = ((VOLVO_GET_BYTE(to_push, 1) & 0x03U) << 8) | VOLVO_GET_BYTE(to_push, 2);
    gas_pressed = acc_ped_val > 50;
    // BrakePedalActive2: set only by the driver's pedal, not by ACC braking (checked on a V40 2018). Without
    // it here, only the stock ACC dropping out ended controls on brake, which doesn't cover lateral-only MADS.
    brake_pressed = (VOLVO_GET_BYTE(to_push, 3) & 0x01U) != 0U;
  }

  // Platform EUCD RX checks
  if ((addr == MSG_FSM0_VOLVO_V60) && (bus == 2)) {
    volvo_forward_camera = true;
    int acc_status = (VOLVO_GET_BYTE(to_push, 2) & 0x07U);
    bool cruise_engaged = (acc_status >= 6);
    pcm_cruise_check(cruise_engaged);
  }

  if ((addr == MSG_PSCM1_VOLVO_V60) && (bus == 0)) {
    // EUCD steering angle signal starts at bytes 2-3; DBC zero maps to raw 32770
    int angle_meas_new = ((VOLVO_GET_BYTE(to_push, 2) << 8) | VOLVO_GET_BYTE(to_push, 3)) - 32770U;
    update_sample(&angle_meas, angle_meas_new);
  }

  if ((addr == MSG_ACC_PEDAL_VOLVO_V60) && (bus == 0)) {
    int acc_ped_val = ((VOLVO_GET_BYTE(to_push, 2) & 0x03U) << 8) | VOLVO_GET_BYTE(to_push, 3);
    gas_pressed = acc_ped_val > 100;
  }

  if ((addr == MSG_SPEED_VOLVO_V60) && (bus == 0)) {
    float speed_kph = ((VOLVO_GET_BYTE(to_push, 6) << 8) | VOLVO_GET_BYTE(to_push, 7)) * 0.01f;
    vehicle_moving = speed_kph > 0.1f;
    UPDATE_VEHICLE_SPEED(speed_kph / 3.6f);
  }
}

static bool volvo_c1_tx_hook(const CANPacket_t *to_send) {
  const AngleSteeringLimits VOLVO_C1_STEERING_LIMITS = {
    .max_angle = 8189,
    .angle_deg_to_can = 1.0f / 0.04395f,
    .angle_rate_up_lookup = {
      {7.0f, 17.0f, 36.0f},
      {2.0f, 0.25f, 0.1f}
    },
    .angle_rate_down_lookup = {
      {7.0f, 17.0f, 36.0f},
      {2.0f, 0.25f, 0.1f}
    },
  };

  bool tx = true;
  int addr = to_send->addr;

  if (addr == MSG_FSM1_VOLVO_C1) {
    int desired_angle = (((VOLVO_GET_BYTE(to_send, 4) & 0x3fU) << 8) | VOLVO_GET_BYTE(to_send, 5)) - 8192U;
    bool lka_active = (VOLVO_GET_BYTE(to_send, 7) & 0x03U) > 0U;

    if (steer_angle_cmd_checks(desired_angle, lka_active, VOLVO_C1_STEERING_LIMITS)) {
      tx = false;
    }
  }

  if (addr == MSG_BTNS_VOLVO_C1) {
    // One button at a time: cancel (ACCStopBtn) always. The set speed buttons + (ACCSetBtn) and
    // - (ACCMinusBtn) only while the stock ACC is engaged with openpilot: with ACC off, either one
    // would engage it at the current speed. The upper bits of byte 6 are state copied from the CEM's frame.
    uint8_t byte6 = VOLVO_GET_BYTE(to_send, 6) & 0x07U;  // ACCMinusBtn, TimeGapIncreaseBtn, TimeGapDecreaseBtn
    uint8_t byte7 = VOLVO_GET_BYTE(to_send, 7);
    bool no_button = (byte6 == 0U) && (byte7 == 0U);
    bool cancel = (byte6 == 0U) && (byte7 == 0x10U);
    bool set_speed_button = ((byte6 == 0x01U) && (byte7 == 0U)) || ((byte6 == 0U) && (byte7 == 0x80U));
    bool allowed = no_button || cancel || (set_speed_button && controls_allowed && cruise_engaged_prev);
    if (!allowed) {
      tx = false;
    }
  }

  return tx;
}

static bool volvo_eucd_tx_hook(const CANPacket_t *to_send) {
  const AngleSteeringLimits VOLVO_EUCD_STEERING_LIMITS = {
    .max_angle = 8189,
    .angle_deg_to_can = 1.0f / 0.0447f,
    .angle_rate_up_lookup = {
      {7.0f, 17.0f, 36.0f},
      {2.0f, 0.25f, 0.1f}
    },
    .angle_rate_down_lookup = {
      {7.0f, 17.0f, 36.0f},
      {2.0f, 0.25f, 0.1f}
    },
  };

  bool tx = true;
  int addr = to_send->addr;

  if (addr == MSG_FSM2_VOLVO_V60) {
    int desired_angle_raw = (((VOLVO_GET_BYTE(to_send, 3) & 0x3fU) << 8) | VOLVO_GET_BYTE(to_send, 4)) - 8192U;
    int desired_angle = (int)(desired_angle_raw * (0.04f / 0.0447f));
    bool lka_active = (VOLVO_GET_BYTE(to_send, 5) & 0x03U) > 0U;

    if (steer_angle_cmd_checks(desired_angle, lka_active, VOLVO_EUCD_STEERING_LIMITS)) {
      tx = false;
    }
  }

  return tx;
}

static bool volvo_c1_fwd_hook(int bus_num, int addr) {
  bool block_msg = true;

  if (volvo_forward_camera) {
    if (bus_num == 0) {
      block_msg = (addr == MSG_PSCM1_VOLVO_C1);
    }
    if (bus_num == 2) {
      block_msg = (addr == MSG_FSM1_VOLVO_C1);
    }
  }

  return block_msg;
}

static bool volvo_eucd_fwd_hook(int bus_num, int addr) {
  bool block_msg = true;

  if (volvo_forward_camera) {
    if (bus_num == 0) {
      block_msg = (addr == MSG_PSCM1_VOLVO_V60);
    }
    if (bus_num == 2) {
      block_msg = (addr == MSG_FSM2_VOLVO_V60);
    }
  }

  return block_msg;
}

static safety_config volvo_c1_init(void) {
  static const CanMsg VOLVO_C1_TX_MSGS[] = {
    {MSG_FSM0_VOLVO_C1, 0, 8, .check_relay = false},
    {MSG_FSM1_VOLVO_C1, 0, 8, .check_relay = true},
    {MSG_FSM2_VOLVO_C1, 0, 8, .check_relay = false},
    {MSG_FSM3_VOLVO_C1, 0, 8, .check_relay = false},
    {MSG_FSM4_VOLVO_C1, 0, 8, .check_relay = false},
    {MSG_BTNS_VOLVO_C1, 0, 8, .check_relay = false},
    {MSG_PSCM0_VOLVO_C1, 2, 8, .check_relay = false},
    {MSG_PSCM1_VOLVO_C1, 2, 8, .check_relay = false},
    {MSG_DIAG_FSM, 2, 8, .check_relay = false},
    {MSG_DIAG_PSCM, 0, 8, .check_relay = false},
    {MSG_DIAG_CEM, 0, 8, .check_relay = false},
    {MSG_DIAG_CVM, 0, 8, .check_relay = false},
    {MSG_DIAG_BROADCAST, 0, 8, .check_relay = false},
    {MSG_DIAG_BROADCAST, 2, 8, .check_relay = false},
  };

  static RxCheck volvo_c1_rx_checks[] = {
    {.msg = {{MSG_FSM0_VOLVO_C1,      2, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_FSM1_VOLVO_C1,      2, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_PSCM0_VOLVO_C1,     0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_PSCM1_VOLVO_C1,     0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_ACC_PEDAL_VOLVO_C1, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_SPEED_VOLVO_C1,     0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  return BUILD_SAFETY_CFG(volvo_c1_rx_checks, VOLVO_C1_TX_MSGS);
}

static safety_config volvo_eucd_init(void) {
  static const CanMsg VOLVO_EUCD_TX_MSGS[] = {
    {MSG_FSM0_VOLVO_V60, 0, 8, .check_relay = false},
    {MSG_FSM1_VOLVO_V60, 0, 8, .check_relay = false},
    {MSG_FSM2_VOLVO_V60, 0, 8, .check_relay = true},
    {MSG_FSM3_VOLVO_V60, 0, 8, .check_relay = false},
    {MSG_FSM4_VOLVO_V60, 0, 8, .check_relay = false},
    {MSG_FSM5_VOLVO_V60, 0, 8, .check_relay = false},
    {MSG_PSCM1_VOLVO_V60, 2, 8, .check_relay = false},
    {MSG_BTNS_VOLVO_V60, 0, 8, .check_relay = false},
    {MSG_DIAG_FSM, 2, 8, .check_relay = false},
    {MSG_DIAG_PSCM, 0, 8, .check_relay = false},
    {MSG_DIAG_CEM, 0, 8, .check_relay = false},
    {MSG_DIAG_CVM, 0, 8, .check_relay = false},
    {MSG_DIAG_BROADCAST, 0, 8, .check_relay = false},
    {MSG_DIAG_BROADCAST, 2, 8, .check_relay = false},
  };

  static RxCheck volvo_eucd_rx_checks[] = {
    {.msg = {{MSG_PSCM1_VOLVO_V60,     0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_FSM0_VOLVO_V60,      2, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_ACC_PEDAL_VOLVO_V60, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_SPEED_VOLVO_V60,     0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  return BUILD_SAFETY_CFG(volvo_eucd_rx_checks, VOLVO_EUCD_TX_MSGS);
}

static safety_config volvo_init(uint16_t param) {
  volvo_forward_camera = false;
  volvo_c1 = GET_FLAG(param, VOLVO_PARAM_C1);

  safety_config ret;
  if (volvo_c1) {
    ret = volvo_c1_init();
  } else {
    ret = volvo_eucd_init();
  }
  return ret;
}

static bool volvo_tx_hook(const CANPacket_t *to_send) {
  bool tx;
  if (volvo_c1) {
    tx = volvo_c1_tx_hook(to_send);
  } else {
    tx = volvo_eucd_tx_hook(to_send);
  }
  return tx;
}

static bool volvo_fwd_hook(int bus_num, int addr) {
  bool block_msg;
  if (volvo_c1) {
    block_msg = volvo_c1_fwd_hook(bus_num, addr);
  } else {
    block_msg = volvo_eucd_fwd_hook(bus_num, addr);
  }
  return block_msg;
}

const safety_hooks volvo_hooks = {
  .init = volvo_init,
  .rx = volvo_rx_hook,
  .tx = volvo_tx_hook,
  .fwd = volvo_fwd_hook,
};
