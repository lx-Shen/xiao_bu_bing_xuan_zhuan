#include "gimbal_link.h"

#include <string.h>

static uint16_t Read_U16_LE(const uint8_t *d) {
  return (uint16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
}

static void Write_U16_LE(uint8_t *d, uint16_t v) {
  d[0] = (uint8_t)(v & 0xFF);
  d[1] = (uint8_t)(v >> 8);
}

static void Gimbal_Link_RxHandler(CAN_Instance *can) {
  if (can == NULL || can->id == NULL || can->rx_len < 8) {
    return;
  }

  Gimbal_Link_Instance *link = (Gimbal_Link_Instance *)can->id;
  const uint8_t *data = can->rx_data;

  if (can->rx_id != BOARD_LINK_ID_RX) {
    return;
  }

  const int16_t vx  = (int16_t)Read_U16_LE(&data[0]);
  const int16_t vy  = (int16_t)Read_U16_LE(&data[2]);
  const int16_t yaw = (int16_t)Read_U16_LE(&data[4]);

  link->cmd.vx_mm   = (float)vx;
  link->cmd.vy_mm   = (float)vy;
  link->cmd.yaw_deg = (float)yaw * 0.01f;
  link->cmd.mode    = data[6];
  link->cmd.seq     = data[7];

  link->rx_count++;
  link->last_rx_tick = HAL_GetTick();
}

Gimbal_Link_Instance *Gimbal_Link_Init(FDCAN_HandleTypeDef *handle) {
  if (handle == NULL || handle->Instance == NULL) {
    return NULL;
  }

  static Gimbal_Link_Instance link_instance;
  memset(&link_instance, 0, sizeof(Gimbal_Link_Instance));
  link_instance.handle = handle;

  CAN_Init_Config_s conf = {
      .handle      = handle,
      .rx_id       = BOARD_LINK_ID_RX,
      .rx_ide      = CAN_ID_STD,
      .rx_callback = Gimbal_Link_RxHandler,
      .id          = &link_instance,
  };
  link_instance.can_rx = CAN_Register(&conf);
  if (link_instance.can_rx == NULL) {
    return NULL;
  }

  return &link_instance;
}

bool Gimbal_Link_IsOnline(const Gimbal_Link_Instance *link) {
  if (link == NULL || link->rx_count == 0) {
    return false;
  }
  return (HAL_GetTick() - link->last_rx_tick) <= BOARD_LINK_TIMEOUT_MS;
}

HAL_StatusTypeDef Gimbal_Link_Send_Status(Gimbal_Link_Instance *link,
                                          float wz_real_rad_s,
                                          uint8_t status) {
  if (link == NULL || link->handle == NULL) {
    return HAL_ERROR;
  }

  float wz_mrad = wz_real_rad_s * 1000.0f;
  if (wz_mrad > 32767.0f)       wz_mrad = 32767.0f;
  else if (wz_mrad < -32768.0f) wz_mrad = -32768.0f;

  uint8_t tx[8] = {0};
  Write_U16_LE(&tx[0], (uint16_t)(int16_t)wz_mrad); /* [0..1] 底盘实测角速度 */
  /* [2..5] 预留给后续裁判系统（热量/弹速），先留 0 */
  tx[6] = status;           /* [6] 状态位 */
  tx[7] = ++link->tx_seq;   /* [7] 心跳计数 */

  return CAN_Transmit(link->handle, BOARD_LINK_ID_TX, CAN_ID_STD, tx, 8);
}
