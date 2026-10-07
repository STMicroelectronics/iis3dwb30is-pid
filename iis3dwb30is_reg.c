/*
 ******************************************************************************
 * @file    iis3dwb30is_reg.c
 * @author  Sensors Software Solution Team
 * @brief   IIS3DWB30IS driver file
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#include "iis3dwb30is_reg.h"

/**
  * @defgroup    IIS3DWB30IS
  * @brief       This file provides a set of functions needed to drive the
  *              iis3dwb30is sensor.
  * @{
  *
  */

/**
  * @defgroup    IIS3DWB30IS_Interfaces_Functions
  * @brief       This section provide a set of functions used to read and
  *              write a generic register of the device.
  *              MANDATORY: return 0 -> no Error.
  * @{
  *
  */

/**
  * @brief  Read generic device register
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  reg   register to read
  * @param  data  pointer to buffer that store the data read(ptr)
  * @param  len   number of consecutive register to read
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t IIS3DWB30IS_WEAK iis3dwb30is_read_reg(const stmdev_ctx_t *ctx, uint8_t reg, uint8_t *data,
                                              uint16_t len)
{
  if (ctx == NULL)
  {
    return -1;
  }

  return ctx->read_reg(ctx->handle, reg, data, len);
}

/**
  * @brief  Write generic device register
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  reg   register to write
  * @param  data  pointer to data to write in register reg(ptr)
  * @param  len   number of consecutive register to write
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t IIS3DWB30IS_WEAK iis3dwb30is_write_reg(const stmdev_ctx_t *ctx, uint8_t reg, const uint8_t *data,
                                               uint16_t len)
{
  if (ctx == NULL)
  {
    return -1;
  }

  return ctx->write_reg(ctx->handle, reg, data, len);
}

/**
  * @}
  *
  */

/**
  * @defgroup  Private_functions
  * @brief     Section collect all the utility functions needed by APIs.
  * @{
  *
  */

static void bytecpy(uint8_t *target, const uint8_t *source)
{
  if ((target != NULL) && (source != NULL))
  {
    *target = *source;
  }
}

static int16_t iis3dwb30is_decode_le_i16(uint8_t low, uint8_t high)
{
  int32_t decoded = 0;

  decoded = (int32_t)high;

  if (decoded >= 128)
  {
    decoded -= 256;
  }

  decoded = (decoded * 256) + (int32_t)low;

  return (int16_t)decoded;
}

/**
  * @}
  *
  */

/**
  * @defgroup  Sensitivity
  * @brief     These functions convert raw-data into engineering units.
  * @{
  *
  */

uint64_t iis3dwb30is_from_lsb_to_us(uint64_t lsb)
{
  return (lsb * 25U);
}

float_t iis3dwb30is_from_lsb_to_celsius(int16_t lsb)
{
  return ((float_t)lsb / 200.0f);
}

float_t iis3dwb30is_16b_from_fs50g_to_mg(int16_t lsb)
{
  return ((float_t)lsb * 1.526f);
}

float_t iis3dwb30is_16b_from_fs100g_to_mg(int16_t lsb)
{
  return ((float_t)lsb * 3.052f);
}

float_t iis3dwb30is_16b_from_fs200g_to_mg(int16_t lsb)
{
  return ((float_t)lsb * 6.104f);
}

float_t iis3dwb30is_16b_from_fs400g_to_mg(int16_t lsb)
{
  return ((float_t)lsb * 12.208f);
}

float_t iis3dwb30is_from_fs50g_to_mg(int32_t lsb)
{
  return ((float_t)lsb * 0.095f);
}

float_t iis3dwb30is_from_fs100g_to_mg(int32_t lsb)
{
  return ((float_t)lsb * 0.191f);
}

float_t iis3dwb30is_from_fs200g_to_mg(int32_t lsb)
{
  return ((float_t)lsb * 0.381f);
}

float_t iis3dwb30is_from_fs400g_to_mg(int32_t lsb)
{
  return ((float_t)lsb * 0.762f);
}

/**
  * @}
  *
  */

/**
  * @defgroup  Utility
  * @brief     These are standard utility functions
  * @{
  *
  */

/**
  * @brief  Device Who am I.[get]
  *
  * @param  ctx    Read / write interface definitions.(ptr)
  * @param  id     Pointer to id buffer
  * @retval        Interface status (MANDATORY: return 0 -> no Error).
  *
  */
int32_t iis3dwb30is_get_device_id(const stmdev_ctx_t *ctx, uint8_t *id)
{
  return iis3dwb30is_read_reg(ctx, IIS3DWB30IS_WHO_AM_I, id, 1);
}

/**
  * @brief  Change memory bank.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      MAIN_MEM_BANK, ISPU_MEM_BANK,
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_mem_bank(const stmdev_ctx_t *ctx, iis3dwb30is_mem_bank_t val)
{
  iis3dwb30is_ram_access_t ram_access;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_RAM_ACCESS, (uint8_t *)&ram_access, 1);

  /* MAIN_MEM_BANK */
  ram_access.page_sel = 0U;
  ram_access.ispu_ram_access_if = 0U;

  if (val == IIS3DWB30IS_ISPU_MEM_BANK)
  {
    ram_access.page_sel = 1U;
  }
  else if (val == IIS3DWB30IS_ISPU_MEM_BANK_RAM_ACCESS)
  {
    ram_access.page_sel = 1U;
    ram_access.ispu_ram_access_if = 1U;
  }
  else
  {
    /* Keep the main memory bank configuration initialized above. */
  }

  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_RAM_ACCESS, (uint8_t *)&ram_access, 1);

  return ret;
}

/**
  * @brief  Change memory bank.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      Pointer to MAIN_MEM_BANK, ISPU_MEM_BANK,
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_mem_bank(const stmdev_ctx_t *ctx, iis3dwb30is_mem_bank_t *val)
{
  iis3dwb30is_ram_access_t ram_access;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_RAM_ACCESS, (uint8_t *)&ram_access, 1);

  if (ram_access.page_sel == 1U)
  {
    *val = IIS3DWB30IS_ISPU_MEM_BANK;
  }
  else
  {
    *val = IIS3DWB30IS_MAIN_MEM_BANK;
  }

  return ret;
}

/**
  * @brief  Perform reboot of the device.
  *
  * @param  ctx        read / write interface definitions
  * @param  timeout_ms timeout (in ms) before aborting the reboot operation.
  *                    (UINT16_MAX means waiting indefinetely)
  * @retval            0: reboot has been performed, -1: error
  *
  */
int32_t iis3dwb30is_reboot(const stmdev_ctx_t *ctx, uint16_t timeout_ms)
{
  iis3dwb30is_device_status_t dstat;
  iis3dwb30is_ctrl3_t ctrl3;
  iis3dwb30is_data_rate_t val;
  bool forever = timeout_ms == UINT16_MAX;
  uint16_t retry = forever ?  UINT16_MAX : timeout_ms + 1U;
  int32_t ret;

  if (ctx->mdelay == NULL)
  {
    ret = -1;
    goto exit;
  }

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  if (ret != 0)
  {
    goto exit;
  }

  /* 1. Set the accelerometer in idle mode. */
  val.odr = IIS3DWB30IS_ODR_IDLE;
  ret = iis3dwb30is_set_xl_data_rate(ctx, val);
  if (ret != 0)
  {
    goto exit;
  }

  /* 2. Wait for the ISPU to go to sleep. */
  do
  {
    ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_DEVICE_STATUS, (uint8_t *)&dstat, 1);
    if (ret != 0)
    {
      goto exit;
    }

    if (!forever)
    {
      retry--;
    }

    if (retry > 0U)
    {
      ctx->mdelay(1U);
    }
  } while (dstat.ispu_core_sleep != 1U && retry > 0U);

  if (dstat.ispu_core_sleep != 1U)
  {
    ret = -1;
    goto exit;
  }

  /* 3. Wait 1 ms. */
  ctx->mdelay(1U);

  /* 4. Set the BOOT bit of the CTRL3 register to 1. */
  ctrl3.boot = 1;
  ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  if (ret != 0)
  {
    goto exit;
  }

  /* 5. Wait 20 ms. */
  ctx->mdelay(20U);

exit:
  return ret;
}

/**
  * @brief  Perform power-on-reset of the device.
  *
  * @param  ctx        read / write interface definitions
  * @param  timeout_ms timeout (in ms) before aborting the reboot operation.
  *                    (UINT16_MAX means waiting indefinetely)
  * @retval            0: power-on-reset has been performed, -1: error
  *
  */
int32_t iis3dwb30is_sw_por(const stmdev_ctx_t *ctx, uint16_t timeout_ms)
{
  iis3dwb30is_device_status_t dstat;
  iis3dwb30is_ram_access_t ram_access = {0};
  iis3dwb30is_data_rate_t val;
  bool forever = timeout_ms == UINT16_MAX;
  uint16_t retry = forever ?  UINT16_MAX : timeout_ms + 1U;
  int32_t ret;

  if (ctx->mdelay == NULL)
  {
    ret = -1;
    goto exit;
  }

  /* 1. Set the accelerometer in idle mode. */
  val.odr = IIS3DWB30IS_ODR_IDLE;
  ret = iis3dwb30is_set_xl_data_rate(ctx, val);
  if (ret != 0)
  {
    goto exit;
  }

  /* 2. Wait for the ISPU to go to sleep. */
  do
  {
    ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_DEVICE_STATUS, (uint8_t *)&dstat, 1);
    if (ret != 0)
    {
      goto exit;
    }

    if (!forever)
    {
      retry--;
    }

    if (retry > 0U)
    {
      ctx->mdelay(1U);
    }
  } while (dstat.ispu_core_sleep != 1U && retry > 0U);

  if (dstat.ispu_core_sleep != 1U)
  {
    ret = -1;
    goto exit;
  }

  /* 3. Wait 1 ms. */
  ctx->mdelay(1U);

  /* 4. Set the SW_POR bit of the RAM_ACCESS register to 1. */
  ram_access.sw_por = 1U;
  ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_RAM_ACCESS, (uint8_t *)&ram_access, 1);
  if (ret != 0)
  {
    goto exit;
  }

  /* 5. Wait 20 ms. */
  ctx->mdelay(20U);

exit:
  return ret;
}

/**
  * @brief  Perform s/w reset of the device.
  *
  * @param  ctx        read / write interface definitions
  * @param  timeout_ms timeout (in ms) before aborting the reboot operation.
  *                    (UINT16_MAX means waiting indefinetely)
  * @retval            0: s/w reset has been performed, -1: error
  *
  */
int32_t iis3dwb30is_sw_reset(const stmdev_ctx_t *ctx, uint16_t timeout_ms)
{
  iis3dwb30is_device_status_t dstat;
  iis3dwb30is_ctrl3_t ctrl3 = {0};
  iis3dwb30is_data_rate_t val;
  bool forever = timeout_ms == UINT16_MAX;
  uint16_t retry = forever ?  UINT16_MAX : timeout_ms + 1U;
  int32_t ret;

  if (ctx->mdelay == NULL)
  {
    ret = -1;
    goto exit;
  }

  /* 1. Set the accelerometer in idle mode. */
  val.odr = IIS3DWB30IS_ODR_IDLE;
  ret = iis3dwb30is_set_xl_data_rate(ctx, val);
  if (ret != 0)
  {
    goto exit;
  }

  /* 2. Wait for the ISPU to go to sleep. */
  do
  {
    ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_DEVICE_STATUS, (uint8_t *)&dstat, 1);
    if (ret != 0)
    {
      goto exit;
    }

    if (!forever)
    {
      retry--;
    }

    if (retry > 0U)
    {
      ctx->mdelay(1U);
    }
  } while (dstat.ispu_core_sleep != 1U && retry > 0U);

  if (dstat.ispu_core_sleep != 1U)
  {
    ret = -1;
    goto exit;
  }

  /* 3. Set the SW_RESET bit to 1. */
  ctrl3.sw_reset = 1;
  ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  if (ret != 0)
  {
    goto exit;
  }

  /* 4. Wait 1 ms. */
  ctx->mdelay(1U);

exit:
  return ret;
}

/**
  * @}
  *
  */

/**
  * @defgroup  device_configuration
  * @brief     These functions configure rate and full scale
  * @{
  *
  */

/**
  * @brief  ODR and burst values.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      enum iis3dwb30is_data_rate_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_xl_data_rate(const stmdev_ctx_t *ctx, iis3dwb30is_data_rate_t val)
{
  iis3dwb30is_ctrl1_t ctrl1;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL1, (uint8_t *)&ctrl1, 1);

  /* write burst when odr is 0 */
  if (val.burst != IIS3DWB30IS_CONTINUOS_MODE)
  {
    ctrl1.burst_cfg = (uint8_t)val.burst & 0x0FU;
    ctrl1.odr_xl = 0U;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL1, (uint8_t *)&ctrl1, 1);
  }

  ctrl1.odr_xl = (uint8_t)val.odr & 0x0FU;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL1, (uint8_t *)&ctrl1, 1);

  return ret;
}

/**
  * @brief  ODR and burst values.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pointer to enum iis3dwb30is_data_rate_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_xl_data_rate(const stmdev_ctx_t *ctx, iis3dwb30is_data_rate_t *val)
{
  iis3dwb30is_ctrl1_t ctrl1;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL1, (uint8_t *)&ctrl1, 1);

  switch (ctrl1.burst_cfg)
  {
    case 0x0U:
      val->burst = IIS3DWB30IS_CONTINUOS_MODE;
      break;

    case 0x1U:
      val->burst = IIS3DWB30IS_TON_UI_TOFF_ISPU;
      break;

    case 0x2U:
      val->burst = IIS3DWB30IS_TON_UI_TOFF_FIFO;
      break;

    case 0x4U:
      val->burst = IIS3DWB30IS_TON_STC_TOFF_UI;
      break;

    case 0x5U:
      val->burst = IIS3DWB30IS_TON_STC_TOFF_ISPU;
      break;

    case 0x6U:
      val->burst = IIS3DWB30IS_TON_STC_TOFF_FIFO;
      break;

    case 0x8U:
      val->burst = IIS3DWB30IS_TON_EXT_TOFF_UI;
      break;

    case 0x9U:
      val->burst = IIS3DWB30IS_TON_EXT_TOFF_ISPU;
      break;

    case 0xaU:
      val->burst = IIS3DWB30IS_TON_EXT_TOFF_FIFO;
      break;

    default:
      val->burst = IIS3DWB30IS_CONTINUOS_MODE;
      break;
  }

  switch (ctrl1.odr_xl)
  {
    case 0U:
      val->odr = IIS3DWB30IS_ODR_IDLE;
      break;

    case 2U:
      val->odr = IIS3DWB30IS_ODR_2KHz5;
      break;

    case 3U:
      val->odr = IIS3DWB30IS_ODR_5KHz;
      break;

    case 4U:
      val->odr = IIS3DWB30IS_ODR_10KHz;
      break;

    case 5U:
      val->odr = IIS3DWB30IS_ODR_20KHz;
      break;

    case 6U:
      val->odr = IIS3DWB30IS_ODR_40KHz;
      break;

    case 7U:
      val->odr = IIS3DWB30IS_ODR_80KHz;
      break;

    case 8U:
      val->odr = IIS3DWB30IS_ODR_160KHz;
      break;

    default:
      val->odr = IIS3DWB30IS_ODR_IDLE;
      break;
  }

  return ret;
}

/**
  * @brief  ODR and burst values.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      enum iis3dwb30is_data_rate_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_xl_full_scale(const stmdev_ctx_t *ctx, iis3dwb30is_fs_xl_t val)
{
  iis3dwb30is_ctrl2_t ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL2, (uint8_t *)&ctrl2, 1);
  ctrl2.fs_xl = (uint8_t)val & 0x07U;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL2, (uint8_t *)&ctrl2, 1);

  return ret;
}

/**
  * @brief  ODR and burst values.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      enum iis3dwb30is_data_rate_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_xl_full_scale(const stmdev_ctx_t *ctx, iis3dwb30is_fs_xl_t *val)
{
  iis3dwb30is_ctrl2_t ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL2, (uint8_t *)&ctrl2, 1);
  switch (ctrl2.fs_xl)
  {
    case 0U:
      *val = IIS3DWB30IS_50g;
      break;

    case 1U:
      *val = IIS3DWB30IS_100g;
      break;

    case 2U:
      *val = IIS3DWB30IS_200g;
      break;

    case 4U:
      *val = IIS3DWB30IS_400g;
      break;

    default:
      *val = IIS3DWB30IS_50g;
      break;
  }

  return ret;
}

/**
  * @brief  XL maximum bandwidth enable.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      enum iis3dwb30is_xl_maxbw_en_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_xl_maxbw_en(const stmdev_ctx_t *ctx, iis3dwb30is_xl_maxbw_en_t val)
{
  iis3dwb30is_ctrl2_t ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL2, (uint8_t *)&ctrl2, 1);
  ctrl2.maxbw_x = val.x_axis_maxbw_en;
  ctrl2.maxbw_y = val.y_axis_maxbw_en;
  ctrl2.maxbw_z = val.z_axis_maxbw_en;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL2, (uint8_t *)&ctrl2, 1);

  return ret;
}

/**
  * @brief  XL maximum bandwidth enable.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      enum iis3dwb30is_xl_maxbw_en_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_xl_maxbw_en(const stmdev_ctx_t *ctx, iis3dwb30is_xl_maxbw_en_t *val)
{
  iis3dwb30is_ctrl2_t ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL2, (uint8_t *)&ctrl2, 1);
  val->x_axis_maxbw_en = ctrl2.maxbw_x;
  val->y_axis_maxbw_en = ctrl2.maxbw_y;
  val->z_axis_maxbw_en = ctrl2.maxbw_z;

  return ret;
}

/**
  * @brief  Block data update.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: bdu off, 1: bdu on
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_block_data_update(const stmdev_ctx_t *ctx, uint8_t val)
{
  iis3dwb30is_ctrl3_t ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  ctrl3.bdu = (uint8_t)val & 0x01U;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);

  return ret;
}

/**
  * @brief  Block data update.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: bdu off, 1: bdu on
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_block_data_update(const stmdev_ctx_t *ctx, uint8_t *val)
{
  iis3dwb30is_ctrl3_t ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  *val = ctrl3.bdu;

  return ret;
}

/**
  * @brief  XL axis configuration.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_xl_data_cfg_t enum
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_xl_data_config(const stmdev_ctx_t *ctx, iis3dwb30is_xl_data_cfg_t val)
{
  iis3dwb30is_ctrl4_t ctrl4;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL4, (uint8_t *)&ctrl4, 1);
  ctrl4.x_axis_enable = val.x_axis_en;
  ctrl4.y_axis_enable = val.y_axis_en;
  ctrl4.z_axis_enable = val.z_axis_en;
  ctrl4.read_mode = (uint8_t)val.read_mode & 0x03U;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL4, (uint8_t *)&ctrl4, 1);

  return ret;
}

/**
  * @brief  XL axis configuration.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pointer to iis3dwb30is_xl_data_cfg_t enum
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_xl_data_config(const stmdev_ctx_t *ctx, iis3dwb30is_xl_data_cfg_t *val)
{
  iis3dwb30is_ctrl4_t ctrl4;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL4, (uint8_t *)&ctrl4, 1);
  val->x_axis_en = ctrl4.x_axis_enable;
  val->y_axis_en = ctrl4.y_axis_enable;
  val->z_axis_en = ctrl4.z_axis_enable;

  switch (ctrl4.read_mode)
  {
    case 0U:
      val->read_mode = IIS3DWB30IS_WRAPAROUND_DISABLED;
      break;

    case 1U:
      val->read_mode = IIS3DWB30IS_WRAPAROUND_1_EN;
      break;

    case 2U:
      val->read_mode = IIS3DWB30IS_WRAPAROUND_2_EN;
      break;

    default:
      val->read_mode = IIS3DWB30IS_WRAPAROUND_DISABLED;
      break;
  }

  return ret;
}

/**
  * @}
  *
  */

/**
  * @defgroup  interrupts
  * @brief     These functions configure the interrupts
  * @{
  *
  */

/**
  * @brief  Configure INT1 and INT2 pins.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      enum iis3dwb30is_int_pin_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_interrupt_pin_mode(const stmdev_ctx_t *ctx, iis3dwb30is_int_pin_t val)
{
  iis3dwb30is_pin_ctrl_t pin;
  iis3dwb30is_if_cfg_t if_cfg;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_PIN_CTRL, (uint8_t *)&pin, 1);
  pin.io_pin_strength = (uint8_t)val.strength & 0x03U;
  pin.pd_dis_int = (uint8_t)val.pd_dis & 0x03U;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_PIN_CTRL, (uint8_t *)&pin, 1);
  if (ret != 0)
  {
    return -1;
  }

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_IF_CFG, (uint8_t *)&if_cfg, 1);
  if_cfg.int_pp_od = (uint8_t)val.pp_od & 0x01U;
  if_cfg.int_active_level = val.int_active_level;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_IF_CFG, (uint8_t *)&if_cfg, 1);


  return ret;
}

/**
  * @brief  Configure INT1 and INT2 pins.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pointer to enum iis3dwb30is_int_pin_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_interrupt_pin_mode(const stmdev_ctx_t *ctx, iis3dwb30is_int_pin_t *val)
{
  iis3dwb30is_pin_ctrl_t pin;
  iis3dwb30is_if_cfg_t if_cfg;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_PIN_CTRL, (uint8_t *)&pin, 1);
  if (ret != 0)
  {
    return -1;
  }

  switch (pin.io_pin_strength)
  {
    case 0U:
      val->strength = IIS3DWB30IS_PAD_STRENGTH_LOWER;
      break;

    case 1U:
      val->strength = IIS3DWB30IS_PAD_STRENGTH_INTERMEDIATE;
      break;

    case 3U:
      val->strength = IIS3DWB30IS_PAD_STRENGTH_HIGHEST;
      break;

    default:
      val->strength = IIS3DWB30IS_PAD_STRENGTH_LOWER;
      break;
  }


  switch (pin.pd_dis_int)
  {
    case 0U:
      val->pd_dis = IIS3DWB30IS_PD_INT1_ON_INT2_ON;
      break;

    case 1U:
      val->pd_dis = IIS3DWB30IS_PD_INT1_OFF_INT2_ON;
      break;

    case 2U:
      val->pd_dis = IIS3DWB30IS_PD_INT1_ON_INT2_OFF;
      break;

    case 3U:
      val->pd_dis = IIS3DWB30IS_PD_INT1_OFF_INT2_OFF;
      break;

    default:
      val->pd_dis = IIS3DWB30IS_PD_INT1_ON_INT2_ON;
      break;
  }

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_IF_CFG, (uint8_t *)&if_cfg, 1);
  if (ret != 0)
  {
    return -1;
  }

  val->int_active_level = if_cfg.int_active_level;

  switch (if_cfg.int_pp_od)
  {
    case 0U:
      val->pp_od = IIS3DWB30IS_PUSH_PULL;
      break;

    case 1U:
      val->pp_od = IIS3DWB30IS_OPEN_DRAIN;
      break;

    default:
      val->pp_od = IIS3DWB30IS_PUSH_PULL;
      break;
  }

  return ret;
}

/**
  * @}
  *
  */

/**
  * @defgroup  bus_cfg
  * @brief     These functions configure various busses
  * @{
  *
  */

/**
  * @brief  I3C configuration.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_i3c_cfg_t enum.
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_i3c_configure(const stmdev_ctx_t *ctx, iis3dwb30is_i3c_cfg_t val)
{
  iis3dwb30is_if_cfg_t if_cfg;
  iis3dwb30is_i3c_ctrl_t i3c_ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_IF_CFG, (uint8_t *)&if_cfg, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_I3C_CTRL, (uint8_t *)&i3c_ctrl, 1);

  if (ret == 0)
  {
    if_cfg.i3c_disable = val.i3c_disable;
    if_cfg.sda_pu_en = val.sda_pu_en;
    i3c_ctrl.int_en_i3c = val.i3c_int_en;
    i3c_ctrl.bus_act_sel = (uint8_t)val.bus_act_sel & 0x03U;
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_IF_CFG, (uint8_t *)&if_cfg, 1);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_I3C_CTRL, (uint8_t *)&i3c_ctrl, 1);
  }

  return ret;
}

/**
  * @brief  I3C configuration.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      poniter to iis3dwb30is_i3c_cfg_t enum.
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_i3c_configure(const stmdev_ctx_t *ctx, iis3dwb30is_i3c_cfg_t *val)
{
  iis3dwb30is_if_cfg_t if_cfg;
  iis3dwb30is_i3c_ctrl_t i3c_ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_IF_CFG, (uint8_t *)&if_cfg, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_I3C_CTRL, (uint8_t *)&i3c_ctrl, 1);

  if (ret == 0)
  {
    val->i3c_disable = if_cfg.i3c_disable;
    val->sda_pu_en = if_cfg.sda_pu_en;
    val->i3c_int_en = i3c_ctrl.int_en_i3c;

    switch (i3c_ctrl.bus_act_sel)
    {
      case 0U:
        val->bus_act_sel = IIS3DWB30IS_I3C_BUS_AVAIL_TIME_2US;
        break;

      case 1U:
        val->bus_act_sel = IIS3DWB30IS_I3C_BUS_AVAIL_TIME_12_5US;
        break;

      case 2U:
        val->bus_act_sel = IIS3DWB30IS_I3C_BUS_AVAIL_TIME_25US;
        break;

      case 3U:
        val->bus_act_sel = IIS3DWB30IS_I3C_BUS_AVAIL_TIME_50US;
        break;

      default:
        val->bus_act_sel = IIS3DWB30IS_I3C_BUS_AVAIL_TIME_50US;
        break;
    }
  }

  return ret;
}

/**
  * @brief  SPI mode.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_spi_mode enum.
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_spi_mode(const stmdev_ctx_t *ctx, iis3dwb30is_spi_mode_t val)
{
  iis3dwb30is_spi_ctrl_t spi_ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_SPI_CTRL, (uint8_t *)&spi_ctrl, 1);

  if (ret == 0)
  {
    spi_ctrl.sim = (uint8_t)val & 0x01U;
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_SPI_CTRL, (uint8_t *)&spi_ctrl, 1);
  }

  return ret;
}

/**
  * @brief  SPI mode.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pointer to iis3dwb30is_spi_mode enum.
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_spi_mode(const stmdev_ctx_t *ctx, iis3dwb30is_spi_mode_t *val)
{
  iis3dwb30is_spi_ctrl_t spi_ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_SPI_CTRL, (uint8_t *)&spi_ctrl, 1);

  if (ret == 0)
  {
    switch (spi_ctrl.sim)
    {
      case 0U:
        *val = IIS3DWB30IS_SPI_4_WIRE;
        break;

      case 1U:
        *val = IIS3DWB30IS_SPI_3_WIRE;
        break;

      default:
        *val = IIS3DWB30IS_SPI_4_WIRE;
        break;
    }
  }

  return ret;
}

/**
  * @}
  *
  */

/**
  * @defgroup  filters
  * @brief     These functions configure the device filters
  * @{
  *
  */

/**
  * @brief  LPF1 filter configuration.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      Filter configuration structure
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_lpf1_cfg(const stmdev_ctx_t *ctx, iis3dwb30is_lpf1_cfg_t val)
{
  iis3dwb30is_st_ctrl_t st_ctrl1;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ST_CTRL, (uint8_t *)&st_ctrl1, 1);

  if (ret == 0)
  {
    st_ctrl1.lpf1_cfg = (uint8_t)val & 0x0FU;
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ST_CTRL, (uint8_t *)&st_ctrl1, 1);
  }

  return ret;
}

/**
  * @brief  LPF1 filter configuration.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      Filter configuration structure
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_lpf1_cfg(const stmdev_ctx_t *ctx, iis3dwb30is_lpf1_cfg_t *val)
{
  iis3dwb30is_st_ctrl_t st_ctrl1;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ST_CTRL, (uint8_t *)&st_ctrl1, 1);

  switch (st_ctrl1.lpf1_cfg)
  {
    case  0U:
      *val = IIS3DWB30IS_LPF1_BW_20KHz;
      break;

    case 1U:
      *val = IIS3DWB30IS_LPF1_BW_17KHz2;
      break;

    case 2U:
      *val = IIS3DWB30IS_LPF1_BW_14KHz7;
      break;

    case 3U:
      *val = IIS3DWB30IS_LPF1_BW_12KHz;
      break;

    case 4U:
      *val = IIS3DWB30IS_LPF1_BW_9KHz32;
      break;

    case 5U:
      *val = IIS3DWB30IS_LPF1_BW_6KHz89;
      break;

    case 6U:
      *val = IIS3DWB30IS_LPF1_BW_4KHz55;
      break;

    case 7U:
      *val = IIS3DWB30IS_LPF1_BW_2KHz56;
      break;

    case 8U:
      *val = IIS3DWB30IS_LPF1_SWITCH_ODR;
      break;

    default:
      *val = IIS3DWB30IS_LPF1_BW_20KHz;
      break;
  }

  return ret;
}

/**
  * @}
  *
  */

/**
  * @defgroup  FIFO
  * @brief     These functions configure the device FIFO
  * @{
  *
  */

/**
  * @brief  FIFO watermark threshold (1 LSb = TAG (1 Byte) + 1 sensor (9 Bytes) written in FIFO).[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      FIFO watermark threshold.
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_fifo_watermark(const stmdev_ctx_t *ctx, uint16_t val)
{
  uint8_t buf[2];
  iis3dwb30is_fifo_ctrl1_t fifo_ctrl1;
  iis3dwb30is_fifo_ctrl2_t fifo_ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL1, buf, 2);

  if (ret == 0)
  {
    bytecpy((uint8_t *)&fifo_ctrl1, &buf[0]);
    bytecpy((uint8_t *)&fifo_ctrl2, &buf[1]);

    fifo_ctrl1.wtm = (uint8_t)(val & 0xffU);
    fifo_ctrl2.wtm = (uint8_t)(val >> 8U) & 0x0FU;
    bytecpy(&buf[0], (uint8_t *)&fifo_ctrl1);
    bytecpy(&buf[1], (uint8_t *)&fifo_ctrl2);
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_FIFO_CTRL1, buf, 2);
  }

  return ret;
}

/**
  * @brief  FIFO watermark threshold (1 LSb = TAG (1 Byte) + 1 sensor (9 Bytes) written in FIFO).[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pointer to FIFO watermark threshold.
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_fifo_watermark(const stmdev_ctx_t *ctx, uint16_t *val)
{
  uint8_t buf[2];
  iis3dwb30is_fifo_ctrl1_t fifo_ctrl1;
  iis3dwb30is_fifo_ctrl2_t fifo_ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL1, buf, 2);

  if (ret == 0)
  {
    bytecpy((uint8_t *)&fifo_ctrl1, &buf[0]);
    bytecpy((uint8_t *)&fifo_ctrl2, &buf[1]);

    *val = (uint16_t)(((uint16_t)fifo_ctrl2.wtm * 256U) |
                      (uint16_t)fifo_ctrl1.wtm);
  }

  return ret;
}

/**
  * @brief  Stop FIFO recording when watermark is reached.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      1: stop enabled, 0: stop disabled.
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_fifo_stop_on_wtm(const stmdev_ctx_t *ctx, uint8_t val)
{
  iis3dwb30is_fifo_ctrl3_t fifo_ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL3, (uint8_t *)&fifo_ctrl3, 1);
  if (ret == 0)
  {
    fifo_ctrl3.stop_on_wtm = val & 0x01U;
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_FIFO_CTRL3, (uint8_t *)&fifo_ctrl3, 1);
  }

  return ret;
}

/**
  * @brief  Stop FIFO recording when watermark is reached.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      1: stop enabled, 0: stop disabled.
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_fifo_stop_on_wtm(const stmdev_ctx_t *ctx, uint8_t *val)
{
  iis3dwb30is_fifo_ctrl3_t fifo_ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL3, (uint8_t *)&fifo_ctrl3, 1);
  *val = fifo_ctrl3.stop_on_wtm;

  return ret;
}

/**
  * @brief  FIFO mode selection.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_fifo_mode_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_fifo_mode(const stmdev_ctx_t *ctx, iis3dwb30is_fifo_mode_t val)
{
  iis3dwb30is_fifo_ctrl3_t fifo_ctrl3;
  iis3dwb30is_ctrl3_t ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL3, (uint8_t *)&fifo_ctrl3, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  if (ret == 0)
  {
    fifo_ctrl3.fifo_mode = (uint8_t)val & 0x07U;
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_FIFO_CTRL3, (uint8_t *)&fifo_ctrl3, 1);

    if (val == IIS3DWB30IS_FIFO_OFF)
    {
      ctrl3.fifo_en = 0U;
    }
    else
    {
      ctrl3.fifo_en = 1U;
    }
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  }

  return ret;
}

/**
  * @brief  FIFO mode selection.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_fifo_mode_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_fifo_mode(const stmdev_ctx_t *ctx, iis3dwb30is_fifo_mode_t *val)
{
  iis3dwb30is_fifo_ctrl3_t fifo_ctrl3;
  iis3dwb30is_ctrl3_t ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL3, (uint8_t *)&fifo_ctrl3, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  if (ret != 0)
  {
    return ret;
  }

  if (ctrl3.fifo_en == 0U)
  {
    *val = IIS3DWB30IS_FIFO_OFF;
    return 0;
  }

  switch (fifo_ctrl3.fifo_mode)
  {
    case 0x0U:
      *val = IIS3DWB30IS_BYPASS_MODE;
      break;

    case 0x1U:
      *val = IIS3DWB30IS_FIFO_MODE;
      break;

    case 0x3U:
      *val = IIS3DWB30IS_CONTINUOUS_TO_FIFO_MODE;
      break;

    case 0x4U:
      *val = IIS3DWB30IS_BYPASS_TO_CONTINUOUS_MODE;
      break;

    case 0x6U:
      *val = IIS3DWB30IS_CONTINUOUS_MODE;
      break;

    case 0x7U:
      *val = IIS3DWB30IS_BYPASS_TO_FIFO_MODE;
      break;

    default:
      *val = IIS3DWB30IS_BYPASS_MODE;
      break;
  }
  return ret;
}

/**
  * @brief  Batching in FIFO buffer of sensor data.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      1: enable, 0: disable (sensors: XL, temp, ISPU).
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_fifo_batch(const stmdev_ctx_t *ctx, iis3dwb30is_fifo_sensor_batch_t val)
{
  uint8_t buf[2];
  iis3dwb30is_fifo_ctrl2_t fifo_ctrl2;
  iis3dwb30is_fifo_ctrl3_t fifo_ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL2, buf, 2);
  if (ret == 0)
  {
    bytecpy((uint8_t *)&fifo_ctrl2, &buf[0]);
    bytecpy((uint8_t *)&fifo_ctrl3, &buf[1]);

    fifo_ctrl2.dec_ts_batch = (uint8_t)val.batch_ts & 0x03U;
    fifo_ctrl3.xl_batch   = val.batch_xl;
    fifo_ctrl3.t_batch    = val.batch_temp;
    fifo_ctrl3.ispu_batch = val.batch_ispu;
    bytecpy(&buf[0], (uint8_t *)&fifo_ctrl2);
    bytecpy(&buf[1], (uint8_t *)&fifo_ctrl3);
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_FIFO_CTRL2, buf, 2);
  }

  return ret;
}

/**
  * @brief  Batching in FIFO buffer of sensor data.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      1: enable, 0: disable (sensors: XL, temp, ISPU).
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_fifo_batch(const stmdev_ctx_t *ctx, iis3dwb30is_fifo_sensor_batch_t *val)
{
  uint8_t buf[2];
  iis3dwb30is_fifo_ctrl2_t fifo_ctrl2;
  iis3dwb30is_fifo_ctrl3_t fifo_ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL2, buf, 2);
  if (ret == 0)
  {
    bytecpy((uint8_t *)&fifo_ctrl2, &buf[0]);
    bytecpy((uint8_t *)&fifo_ctrl3, &buf[1]);

    switch (fifo_ctrl2.dec_ts_batch)
    {
      case 0U:
        val->batch_ts = IIS3DWB30IS_TMSTMP_NOT_BATCHED;
        break;

      case 1U:
        val->batch_ts = IIS3DWB30IS_TMSTMP_DEC_1;
        break;

      case 2U:
        val->batch_ts = IIS3DWB30IS_TMSTMP_DEC_8;
        break;

      case 3U:
        val->batch_ts = IIS3DWB30IS_TMSTMP_DEC_32;
        break;

      default:
        val->batch_ts = IIS3DWB30IS_TMSTMP_NOT_BATCHED;
        break;
    }

    val->batch_xl   = fifo_ctrl3.xl_batch;
    val->batch_temp = fifo_ctrl3.t_batch;
    val->batch_ispu = fifo_ctrl3.ispu_batch;
  }

  return ret;
}

/**
  * @brief  Configure FIFO ISPU control.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_fifo_ispu_ctrl_batch_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_fifo_ispu_ctrl(const stmdev_ctx_t *ctx,
                                       iis3dwb30is_fifo_ispu_ctrl_batch_t val)
{
  iis3dwb30is_fifo_ctrl2_t fifo_ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL2, (uint8_t *)&fifo_ctrl2, 1);
  if (ret == 0)
  {
    fifo_ctrl2.fifo_read_from_ispu   = val.read_from_ispu;
    fifo_ctrl2.fifo_trigger_cfg      = (uint8_t)val.trigger & 0x01U;
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_FIFO_CTRL2, (uint8_t *)&fifo_ctrl2, 1);
  }

  return ret;
}

/**
  * @brief  Configure FIFO ISPU control.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_fifo_ispu_ctrl_batch_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_fifo_ispu_ctrl(const stmdev_ctx_t *ctx,
                                       iis3dwb30is_fifo_ispu_ctrl_batch_t *val)
{
  iis3dwb30is_fifo_ctrl2_t fifo_ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_CTRL2, (uint8_t *)&fifo_ctrl2, 1);
  if (ret != 0)
  {
    return ret;
  }

  val->read_from_ispu = fifo_ctrl2.fifo_read_from_ispu;
  switch (fifo_ctrl2.fifo_trigger_cfg)
  {
    case 0U:
      val->trigger = IIS3DWB30IS_FIFO_TRIGGER_ISPU;
      break;

    case 1U:
      val->trigger = IIS3DWB30IS_FIFO_TRIGGER_INT2;
      break;

    default:
      val->trigger = IIS3DWB30IS_FIFO_TRIGGER_ISPU;
      break;
  }

  return ret;
}

int32_t iis3dwb30is_get_fifo_status(const stmdev_ctx_t *ctx, iis3dwb30is_fifo_status_t *val)
{
  uint8_t buff[2];
  iis3dwb30is_fifo_status2_t status;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_STATUS1, buff, 2);
  if (ret != 0)
  {
    return ret;
  }

  bytecpy((uint8_t *)&status, &buff[1]);

  val->fifo_ovr  = status.fifo_ovr_ia;
  val->fifo_full = status.fifo_full_ia;
  val->fifo_th   = status.fifo_wtm_ia;

  val->fifo_level =
    ((uint16_t)buff[0] |
     ((uint16_t)buff[1] << 8U)) & 0x0FFFU;

  return ret;
}

/**
  * @brief  FIFO raw data output[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_fifo_out_raw_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_fifo_out_raw(const stmdev_ctx_t *ctx, uint8_t *fifo_buf, uint16_t cnt)
{
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_FIFO_DATA_OUT_TAG, fifo_buf, FIFO_ROW_LEN * cnt);

  return ret;
}

/**
  * @brief  FIFO data process[get]
  *
  * @param  fifo_buf FIFO buffer
  * @param  val      iis3dwb30is_fifo_out_raw_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_fifo_process(const uint8_t *fifo_buf, iis3dwb30is_fifo_out_raw_t *val)
{
  uint8_t fifo_tag;
  const uint8_t *datap;
  uint8_t i;
  uint32_t packed = 0U;
  uint32_t magnitude = 0U;
  uint32_t sign_weight = 0U;
  int32_t ret = 0;

  fifo_tag = fifo_buf[0];
  datap = &fifo_buf[1];

  switch (fifo_tag)
  {
    case 0x00U:
      val->tag = IIS3DWB30IS_TAG_EMPTY;
      break;

    case 0x10U:
      val->tag = IIS3DWB30IS_TAG_XL;

      packed = ((uint32_t)datap[2] * 65536U) +
               ((uint32_t)datap[1] * 256U) +
               (uint32_t)datap[0];

      magnitude = packed & 0x0007FFFFU;
      sign_weight = packed & 0x00080000U;
      val->xl.x_raw = (int32_t)magnitude - (int32_t)sign_weight;

      packed = ((uint32_t)datap[5] * 65536U) +
               ((uint32_t)datap[4] * 256U) +
               (uint32_t)datap[3];

      magnitude = packed & 0x0007FFFFU;
      sign_weight = packed & 0x00080000U;
      val->xl.y_raw = (int32_t)magnitude - (int32_t)sign_weight;

      packed = ((uint32_t)datap[8] * 65536U) +
               ((uint32_t)datap[7] * 256U) +
               (uint32_t)datap[6];

      magnitude = packed & 0x0007FFFFU;
      sign_weight = packed & 0x00080000U;
      val->xl.z_raw = (int32_t)magnitude - (int32_t)sign_weight;
      break;

    case 0x18U:
      val->tag = IIS3DWB30IS_TAG_TEMP;

      val->temp_raw = (int16_t)datap[2];
      val->temp_raw = (int16_t)((val->temp_raw * 256) + (int16_t)datap[1]);
      break;

    case 0x20U:
      val->tag = IIS3DWB30IS_TAG_TS;

      val->ts_raw = (uint64_t)datap[4];
      val->ts_raw = (val->ts_raw * 256U) + (uint64_t)datap[3];
      val->ts_raw = (val->ts_raw * 256U) + (uint64_t)datap[2];
      val->ts_raw = (val->ts_raw * 256U) + (uint64_t)datap[1];
      val->ts_raw = (val->ts_raw * 256U) + (uint64_t)datap[0];
      break;

    default:
      /* unknown tag */
      ret = -1;
      break;
  }

  if (ret == 0)
  {
    /* always return register raw data */
    for (i = 0U; i < (FIFO_ROW_LEN - 1U); i++)
    {
      val->raw[i] = datap[i];
    }
  }

  return ret;
}

/**
  * @brief  COUNTER ODR configuration.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      cnt_bdr_th value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_counter_bdr_cfg(const stmdev_ctx_t *ctx, uint16_t val)
{
  iis3dwb30is_counter_bdr_h_t bdr_h;
  iis3dwb30is_counter_bdr_l_t bdr_l;
  int32_t ret;

  if (val > 4096U)
  {
    return -1;
  }

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_COUNTER_BDR_H, (uint8_t *)&bdr_h, 1);

  if (ret != 0)
  {
    return ret;
  }

  bdr_l.cnt_bdr_th = (uint8_t)(val & 0xFFU);
  bdr_h.cnt_bdr_th = (uint8_t)(val / 256U) & 0x0FU;

  ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_COUNTER_BDR_L, (uint8_t *)&bdr_l, 1);
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_COUNTER_BDR_H, (uint8_t *)&bdr_h, 1);

  return ret;
}

/**
  * @brief  COUNTER ODR configuration.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      cnt_bdr_th value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_counter_bdr_cfg(const stmdev_ctx_t *ctx, uint16_t *val)
{
  iis3dwb30is_counter_bdr_h_t bdr_h;
  iis3dwb30is_counter_bdr_l_t bdr_l;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_COUNTER_BDR_L, (uint8_t *)&bdr_l, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_COUNTER_BDR_H, (uint8_t *)&bdr_h, 1);

  if (ret != 0)
  {
    return ret;
  }

  *val = (uint16_t)(((uint16_t)bdr_h.cnt_bdr_th * 256U) +
                    (uint16_t)bdr_l.cnt_bdr_th);

  return ret;
}

/**
  * @}
  *
  */

/**
  * @defgroup ispu
  * @brief    ispu
  * @{/
  *
  */

/**
  * @brief  ISPU enable
  *
  * @param  ctx      read / write interface definitions
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_ispu_enable(const stmdev_ctx_t *ctx, uint8_t val)
{
  iis3dwb30is_ctrl3_t ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  ctrl3.ispu_en = val & 0x1U;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);

  return ret;
}

/**
  * @brief  ISPU reset
  *
  * @param  ctx      read / write interface definitions
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_ispu_reset(const stmdev_ctx_t *ctx)
{
  iis3dwb30is_ispu_ctrl2_t ctrl;
  int32_t ret;

  /* assert reset bit */
  ctrl.sw_reset_ispu = 1;
  ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CTRL2, (uint8_t *)&ctrl, 1);

  /* wait at least 100 usecs */
  ctx->mdelay(1);

  /* de-assert reset bit */
  ctrl.sw_reset_ispu = 0;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CTRL2, (uint8_t *)&ctrl, 1);

  return ret;
}

/**
  * @brief  ispu TIMESTAMP_EN.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: disable timestamp, 1: enable timestamp
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_ispu_timestamp_en(const stmdev_ctx_t *ctx, uint8_t val)
{
  iis3dwb30is_ispu_ctrl2_t ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CTRL2, (uint8_t *)&ctrl, 1);
  if (ret == 0)
  {
    ctrl.timestamp_en = val & 0x01U;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CTRL2, (uint8_t *)&ctrl, 1);
  }

  return ret;
}

/**
  * @brief  ispu TIMESTAMP_EN.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: disable timestamp, 1: enable timestamp
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_timestamp_en(const stmdev_ctx_t *ctx, uint8_t *val)
{
  iis3dwb30is_ispu_ctrl2_t ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CTRL2, (uint8_t *)&ctrl, 1);
  *val = ctrl.timestamp_en;

  return ret;
}

/**
  * @brief  ispu rate.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      rate values (iis3dwb30is_ispu_rate_t)
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_ispu_rate(const stmdev_ctx_t *ctx, iis3dwb30is_ispu_rate_t val)
{
  iis3dwb30is_ispu_ctrl1_t ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  if (ret == 0)
  {
    ctrl.ispu_rate = (uint8_t)val & 0x0FU;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  }

  return ret;
}

/**
  * @brief  ispu rate.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      rate values (iis3dwb30is_ispu_rate_t)
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_rate(const stmdev_ctx_t *ctx, iis3dwb30is_ispu_rate_t *val)
{
  iis3dwb30is_ispu_ctrl1_t ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  switch (ctrl.ispu_rate)
  {
    case 0U:
      *val = IIS3DWB30IS_ISPU_RATE_IDLE;
      break;

    case 2U:
      *val = IIS3DWB30IS_ISPU_RATE_2KHz5;
      break;

    case 3U:
      *val = IIS3DWB30IS_ISPU_RATE_5KHz;
      break;

    case 4U:
      *val = IIS3DWB30IS_ISPU_RATE_10KHz;
      break;

    case 5U:
      *val = IIS3DWB30IS_ISPU_RATE_20KHz;
      break;

    case 6U:
      *val = IIS3DWB30IS_ISPU_RATE_40KHz;
      break;

    case 7U:
      *val = IIS3DWB30IS_ISPU_RATE_80KHz;
      break;

    default:
      *val = IIS3DWB30IS_ISPU_RATE_IDLE;
      break;
  }

  return ret;
}

/**
  * @brief  ispu bdu.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: bdu disabled, 1: bdu enabled
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_ispu_bdu(const stmdev_ctx_t *ctx, uint8_t val)
{
  iis3dwb30is_ispu_ctrl1_t ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  if (ret == 0)
  {
    ctrl.ispu_bdu = val & 0x01U;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  }

  return ret;
}

/**
  * @brief  ispu bdu.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: bdu disabled, 1: bdu enabled
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_bdu(const stmdev_ctx_t *ctx, uint8_t *val)
{
  iis3dwb30is_ispu_ctrl1_t ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  *val = ctrl.ispu_bdu;

  return ret;
}

/**
  * @brief  ispu grant register access.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: access disabled, 1: access enabled
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_grant_ispu_regs_access(const stmdev_ctx_t *ctx, uint8_t val)
{
  iis3dwb30is_ispu_ctrl1_t ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  if (ret == 0)
  {
    ctrl.reg_access_confirm = val & 0x01U;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  }

  return ret;
}

/**
  * @brief  ispu register access.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: access disabled, 1: access enabled
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_grant_ispu_regs_access(const stmdev_ctx_t *ctx, uint8_t *val)
{
  iis3dwb30is_ispu_ctrl1_t ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  *val = ctrl.reg_access_confirm;

  return ret;
}

/**
  * @brief  ispu trigger interrupt.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: clear interrupt trigger, 1: assert interrupt trigger
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_ispu_trigger_interrupt(const stmdev_ctx_t *ctx, uint8_t val)
{
  iis3dwb30is_ispu_ctrl1_t ctrl;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  if (ret == 0)
  {
    ctrl.loprio_user_trig = val & 0x01U;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CTRL1, (uint8_t *)&ctrl, 1);
  }

  return ret;
}

/**
  * @brief  ispu status.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_ispu_int_status_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_status(const stmdev_ctx_t *ctx, iis3dwb30is_ispu_int_status_t *val)
{
  uint8_t reg[2];
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_INT_STATUS1_MAINPAGE, reg, 2);
  if (ret == 0)
  {
    if (val != NULL)
    {
      uint8_t *ia_p = (uint8_t *)&val->ispu_ia;

      bytecpy(&ia_p[0], &reg[0]);
      bytecpy(&ia_p[1], &reg[1]);
    }
    else
    {
      ret = -1;
    }
  }

  return ret;
}

/**
  * @brief  ispu tpf.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      tpf value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_tpf(const stmdev_ctx_t *ctx, uint8_t *val)
{
  return iis3dwb30is_read_reg(ctx, IIS3DWB30IS_TPF, val, 1);
}

/**
  * @brief  ispu device status.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_ispu_dev_status_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_dev_status(const stmdev_ctx_t *ctx,
                                        iis3dwb30is_ispu_dev_status_t *val)
{
  iis3dwb30is_device_status_t status;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_DEVICE_STATUS, (uint8_t *)&status, 1);
  if (ret == 0)
  {
    val->ctrl_access = status.ispu_ctrl_access;
    val->core_sleep = status.ispu_core_sleep;
  }

  return ret;
}

/**
  * @brief  ispu loprio configuration.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_ispu_loprio_cfg_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_ispu_loprio_cfg(const stmdev_ctx_t *ctx,
                                        iis3dwb30is_ispu_loprio_cfg_t val)
{
  iis3dwb30is_ispu_loprio_en_t loprio;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_LOPRIO_EN, (uint8_t *)&loprio, 1);
  if (ret == 0)
  {
    loprio.loprio_fifo_en = val.fifo_en;
    loprio.loprio_sleepcnt_en = val.sleepcnt_en;
    loprio.loprio_ext_trg_en = val.ext_trg_en;
    loprio.loprio_user_trg_en = val.user_trg_en;
    loprio.loprio_temp_en = val.temp_en;

    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_LOPRIO_EN, (uint8_t *)&loprio, 1);
  }

  return ret;
}

/**
  * @brief  ispu loprio configuration.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_ispu_loprio_cfg_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_loprio_cfg(const stmdev_ctx_t *ctx,
                                        iis3dwb30is_ispu_loprio_cfg_t *val)
{
  iis3dwb30is_ispu_loprio_en_t loprio;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_LOPRIO_EN, (uint8_t *)&loprio, 1);
  if (ret == 0)
  {
    val->fifo_en = loprio.loprio_fifo_en;
    val->sleepcnt_en = loprio.loprio_sleepcnt_en;
    val->ext_trg_en = loprio.loprio_ext_trg_en;
    val->user_trg_en = loprio.loprio_user_trg_en;
    val->temp_en = loprio.loprio_temp_en;
  }

  return ret;
}

/**
  * @}
  *
  */

/**
  * @defgroup ispu page
  * @brief    control interaction with ISPU
  * @{/
  *
  */

/**
  * @brief  Boot ISPU core[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      IIS3DWB30IS_ISPU_TURN_ON / IIS3DWB30IS_ISPU_TURN_OFF
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_ispu_boot(const stmdev_ctx_t *ctx,
                                  iis3dwb30is_ispu_boot_latched_t val)
{
  iis3dwb30is_ispu_config_t ispu_config = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_config, 1);
  if (ret != 0)
  {
    goto exit;
  }

  if (val == IIS3DWB30IS_ISPU_TURN_ON)
  {
    ispu_config.rst_n = 1U;
    ispu_config.clk_dis = 0U;
  }
  else
  {
    ispu_config.rst_n = 0U;
    ispu_config.clk_dis = 1U;
  }
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_config, 1);

exit:
  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  Enables latched ISPU interrupt.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_ispu_int_latched_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_ispu_int_latched(const stmdev_ctx_t *ctx,
                                         iis3dwb30is_ispu_int_latched_t val)
{
  iis3dwb30is_ispu_config_t ispu_config = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_config, 1);
  if (ret != 0)
  {
    goto exit;
  }

  ispu_config.latched = ((uint8_t)val & 0x3U);
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_config, 1);

exit:
  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  Enables latched ISPU interrupt.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_ispu_int_latched_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_int_latched(const stmdev_ctx_t *ctx,
                                         iis3dwb30is_ispu_int_latched_t *val)
{
  iis3dwb30is_ispu_config_t ispu_config = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_config, 1);
  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);
  if (ret != 0)
  {
    return ret;
  }

  switch ((ispu_config.latched))
  {
    case 0x00U:
      *val = IIS3DWB30IS_ISPU_INT_PULSED_PIN_PULSED;
      break;

    case 0x01U:
      *val = IIS3DWB30IS_ISPU_INT_LATCHED_PIN_PULSED;
      break;

    case 0x02U:
    case 0x03U:
      *val = IIS3DWB30IS_ISPU_INT_LATCHED_PIN_LATCHED;
      break;

    default:
      *val = IIS3DWB30IS_ISPU_INT_PULSED_PIN_PULSED;
      break;
  }

  return ret;
}

/**
  * @brief  returns ISPU boot status
  *
  * @param  ctx      read / write interface definitions
  * @param  val      IIS3DWB30IS_ISPU_BOOT_IN_PROGRESS / IIS3DWB30IS_ISPU_BOOT_ENDED
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_ispu_get_boot_status(const stmdev_ctx_t *ctx,
                                         iis3dwb30is_ispu_boot_end_t *val)
{
  iis3dwb30is_ispu_status_t ispu_boot_status = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_STATUS, (uint8_t *)&ispu_boot_status, 1);
  if (ret == 0)
  {
    *val = (iis3dwb30is_ispu_boot_end_t)ispu_boot_status.boot_end;
  }
  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

static int32_t iis3dwb30is_ispu_sel_memory_addr(const stmdev_ctx_t *ctx, uint16_t mem_addr)
{
  uint8_t mem_addr_l = 0, mem_addr_h = 0;
  int32_t ret = 0;

  mem_addr_l = (uint8_t)(mem_addr & 0xFFU);
  mem_addr_h = (uint8_t)(mem_addr / 256U);
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_MEM_ADDR2,
                               (uint8_t *)&mem_addr_h, 1);
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_MEM_ADDR1,
                               (uint8_t *)&mem_addr_l, 1);

  return ret;
}

/**
  * @brief  ISPU write memory. ISPU clock is disabled inside the routine.
  *
  * @param  ctx      read / write interface definitions
  * @param  mem_sel  IIS3DWB30IS_ISPU_DATA_RAM_MEMORY, IIS3DWB30IS_ISPU_PROGRAM_RAM_MEMORY
  * @param  mem_addr relative memory address in memory, i.e.
  *                  [0x0 - 0x7FFF] for Program RAM (32KB)
  *                  [0x0 - 0xDFFF] for Data RAM (56KB)
  * @param  mem_data memory data
  * @param  len      data length
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_ispu_write_memory(const stmdev_ctx_t *ctx,
                                      iis3dwb30is_ispu_memory_type_t mem_sel,
                                      uint16_t mem_addr, const uint8_t *mem_data, uint16_t len)
{
  iis3dwb30is_ispu_mem_sel_t ispu_mem_sel = {0};
  iis3dwb30is_ispu_config_t ispu_cfg = {0};
  uint8_t clk_dis = 0;
  int32_t ret = 0;

  if (ctx->mdelay == NULL)
  {
    return -1;
  }

  if (mem_sel == IIS3DWB30IS_ISPU_DATA_RAM_MEMORY)
  {
    /* Data RAM size is 56KB */
    if (mem_addr >= 0xE000U)
    {
      goto exit;
    }

    /* transform address into physical */
    mem_addr += IIS3DWB30IS_ISPU_DATA_RAM_START;
  }
  else
  {
    /* Program RAM size is 8KB */
    if (mem_addr >= 0x8000U)
    {
      goto exit;
    }
  }

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK_RAM_ACCESS);
  if (ret == 0)
  {
    ctx->mdelay(1); /* latency of 450 us */

    /* disable ISPU clock */
    ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_cfg, 1);
    if (ret != 0)
    {
      goto exit;
    }
    clk_dis = ispu_cfg.clk_dis;
    ispu_cfg.clk_dis = 1;
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_cfg, 1);
    if (ret != 0)
    {
      goto exit;
    }

    /* select memory to be written */
    ispu_mem_sel.read_ram = 0;
    ispu_mem_sel.rom_sel = (uint8_t)mem_sel & 0x01U;
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_MEM_SEL, (uint8_t *)&ispu_mem_sel, 1);
    if (ret != 0)
    {
      goto exit;
    }

    /* select memory address */
    ret += iis3dwb30is_ispu_sel_memory_addr(ctx, mem_addr);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_MEM_DATA_1, &mem_data[0], len);

    if (ret != 0)
    {
      goto exit;
    }

    /* set ISPU clock back to previous value */
    ispu_cfg.clk_dis = clk_dis & 0x01U;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_cfg, 1);
    if (ret != 0)
    {
      goto exit;
    }
  }

exit:
  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU read memory. ISPU clock is disabled inside the routine.
  *
  * @param  ctx      read / write interface definitions
  * @param  mem_sel  IIS3DWB30IS_ISPU_DATA_RAM_MEMORY, IIS3DWB30IS_ISPU_PROGRAM_RAM_MEMORY
  * @param  mem_addr relative memory address in memory, i.e.
  *                  [0x0 - 0x7FFF] for Program RAM (32KB)
  *                  [0x0 - 0xDFFF] for Data RAM (56KB)
  * @param  mem_data memory data
  * @param  len      data length
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_ispu_read_memory(const stmdev_ctx_t *ctx,
                                     iis3dwb30is_ispu_memory_type_t mem_sel,
                                     uint16_t mem_addr, uint8_t *mem_data, uint16_t len)
{
  iis3dwb30is_ispu_mem_sel_t ispu_mem_sel = {0};
  iis3dwb30is_ispu_config_t ispu_cfg = {0};
  uint8_t clk_dis = 0;
  int32_t ret = 0;
  uint8_t dummy[2];

  if (mem_sel == IIS3DWB30IS_ISPU_DATA_RAM_MEMORY)
  {
    /* Data RAM size is 56KB */
    if (mem_addr >= 0xE000U)
    {
      goto exit;
    }

    /* transform address into physical */
    mem_addr += IIS3DWB30IS_ISPU_DATA_RAM_START;
  }
  else
  {
    /* Program RAM size is 8KB */
    if (mem_addr >= 0x8000U)
    {
      goto exit;
    }
  }

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK_RAM_ACCESS);
  if (ret == 0)
  {
    /* disable ISPU clock */
    ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_cfg, 1);
    if (ret != 0)
    {
      goto exit;
    }
    clk_dis = ispu_cfg.clk_dis;
    ispu_cfg.clk_dis = 1;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_cfg, 1);
    if (ret != 0)
    {
      goto exit;
    }

    /* select memory to be read */
    ispu_mem_sel.read_ram = 1;
    ispu_mem_sel.rom_sel = (uint8_t)mem_sel & 0x01U;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_MEM_SEL, (uint8_t *)&ispu_mem_sel, 1);
    if (ret != 0)
    {
      goto exit;
    }

    /* select memory address */
    ret += iis3dwb30is_ispu_sel_memory_addr(ctx, mem_addr);
    if (ret != 0)
    {
      goto exit;
    }

    /* read data */
    ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_MEM_DATA_1, dummy, 2);
    if (ret != 0)
    {
      goto exit;
    }
    ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_MEM_DATA_1, &mem_data[0], len);
    if (ret != 0)
    {
      goto exit;
    }

    /* set ISPU clock back to previous value */
    ispu_cfg.clk_dis = clk_dis & 0x01U;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_CONFIG, (uint8_t *)&ispu_cfg, 1);
  }

exit:
  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU write flags (IF2S)
  *
  * @param  ctx      read / write interface definitions
  * @param  data     ISPU flags
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_ispu_write_flags(const stmdev_ctx_t *ctx, uint16_t data)
{
  uint8_t flag = 0U;
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  if (ret == 0)
  {
    /* write the flags */
    flag = (uint8_t)(data / 256U);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_IF2S_FLAG_H, &flag, 1);

    flag = (uint8_t)(data & 0xffU);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_IF2S_FLAG_L, &flag, 1);
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU read flags (S2IF)
  *
  * @param  ctx      read / write interface definitions
  * @param  data     ISPU flags
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_ispu_read_flags(const stmdev_ctx_t *ctx, uint16_t *data)
{
  uint8_t buff[2] = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);

  /* read the flags */
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_S2IF_FLAG_L, buff, 2);
  if (ret == 0)
  {
    data[0] = (uint16_t)buff[1];
    data[0] = (uint16_t)((data[0] * 256U) + (uint16_t)buff[0]);
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU clear flags (S2IF)
  *
  * @param  ctx      read / write interface definitions
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_ispu_clear_flags(const stmdev_ctx_t *ctx)
{
  uint8_t data = 1;
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);

  if (ret == 0)
  {
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_S2IF_FLAG_H, &data, 1);
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU DOUT registers.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      ISPU DOUT output registers.
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_read_data_raw(const stmdev_ctx_t *ctx,
                                           uint8_t *val,
                                           uint8_t len)
{
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  if (ret == 0)
  {
    ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_DOUT_00_L, val, len);
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU int1_ctrl.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      ISPU int1_ctrl register value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_int1_ctrl(const stmdev_ctx_t *ctx, uint16_t *val)
{
  uint8_t buff[2] = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  if (ret == 0)
  {
    /* read int1_ctrl reg */
    ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_INT1_CTRL1, &buff[0], 2);

    if (ret == 0)
    {
      *val = (uint16_t)buff[1];
      *val = (uint16_t)((*val * 256U) + (uint16_t)buff[0]);
    }
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU int1_ctrl.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      ISPU int1_ctrl register value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_ispu_int1_ctrl(const stmdev_ctx_t *ctx, uint16_t val)
{
  uint8_t buff[2] = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  if (ret == 0)
  {
    /* write the int1_ctrl reg */
    buff[1] = (uint8_t)((val >>  8) & 0xffU);
    buff[0] = (uint8_t)(val & 0xffU);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_INT1_CTRL1, buff, 2);
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU int2_ctrl.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      ISPU int2_ctrl register value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_int2_ctrl(const stmdev_ctx_t *ctx, uint16_t *val)
{
  uint8_t buff[2] = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  if (ret == 0)
  {
    /* read int1_ctrl reg */
    ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_INT2_CTRL1, &buff[0], 2);

    if (ret == 0)
    {
      *val = (uint16_t)buff[1];
      *val = (uint16_t)((*val * 256U) + (uint16_t)buff[0]);
    }
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU int2_ctrl.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      ISPU int2_ctrl register value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_ispu_int2_ctrl(const stmdev_ctx_t *ctx, uint16_t val)
{
  uint8_t buff[2] = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  if (ret == 0)
  {
    /* write the int1_ctrl reg */
    buff[1] = (uint8_t)((val >>  8) & 0xffU);
    buff[0] = (uint8_t)(val & 0xffU);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_INT2_CTRL1, buff, 2);
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU int_status.[get]
  *         You may also use `int32_t iis3dwb30is_ispu_status_get()` which is a
  *         more efficient API.
  *
  * @param  ctx      read / write interface definitions
  * @param  val      ISPU int2_status register value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_int_status(const stmdev_ctx_t *ctx, uint16_t *val)
{
  uint8_t buff[2] = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  if (ret == 0)
  {
    /* read ISPU int_status reg */
    ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_INT_STATUS1, &buff[0], 2);

    if (ret == 0)
    {
      *val = (uint16_t)buff[1];
      *val = (uint16_t)((*val * 256U) + (uint16_t)buff[0]);
    }
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU algo.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      ISPU algo register value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_ispu_algo(const stmdev_ctx_t *ctx, uint16_t *val)
{
  uint8_t buff[2] = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  if (ret == 0)
  {
    /* read ispu algo reg */
    ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_ISPU_ALGO1, &buff[0], 2);

    if (ret == 0)
    {
      *val = (uint16_t)buff[1];
      *val = (uint16_t)((*val * 256U) + (uint16_t)buff[0]);
    }
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @brief  ISPU algo.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      ISPU algo register value
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_ispu_algo(const stmdev_ctx_t *ctx, uint16_t val)
{
  uint8_t buff[2] = {0};
  int32_t ret = 0;

  ret = iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_ISPU_MEM_BANK);
  if (ret == 0)
  {
    /* write the algo reg */
    buff[1] = (uint8_t)((val >>  8) & 0xffU);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_ALGO2, &buff[1], 1);

    buff[0] = (uint8_t)(val & 0xffU);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_ISPU_ALGO1, &buff[0], 1);
  }

  ret += iis3dwb30is_set_mem_bank(ctx, IIS3DWB30IS_MAIN_MEM_BANK);

  return ret;
}

/**
  * @}
  *
  */

/**
  * @brief  SLEEPCNT configuration.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_slpcnt_cfg_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_sleepcnt_cfg(const stmdev_ctx_t *ctx, iis3dwb30is_slpcnt_cfg_t val)
{
  iis3dwb30is_sleepcnt_cfg_t cfg;
  uint8_t threshold[2];
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_SLEEPCNT_CFG, (uint8_t *)&cfg, 1);
  if (ret == 0)
  {
    threshold[0] = (uint8_t)(val.threshold_val & 0xFFU);
    threshold[1] = (uint8_t)(val.threshold_val / 256U);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_SLEEPCNT_TH_L, threshold, 2);

    cfg.rst_sleepcnt = val.reset;
    cfg.enable_sleepcnt = val.enable;
    cfg.tick_sel = (uint8_t)val.tick_sel & 0x01U;
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_SLEEPCNT_CFG, (uint8_t *)&cfg, 1);
  }

  return ret;
}

/**
  * @brief  SLEEPCNT configuration.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pointer to iis3dwb30is_slpcnt_cfg_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_sleepcnt_cfg(const stmdev_ctx_t *ctx, iis3dwb30is_slpcnt_cfg_t *val)
{
  iis3dwb30is_sleepcnt_cfg_t cfg;
  uint8_t threshold[2];
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_SLEEPCNT_CFG, (uint8_t *)&cfg, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_SLEEPCNT_TH_L, threshold, 2);
  if (ret == 0)
  {
    val->threshold_val = (uint16_t)threshold[1];
    val->threshold_val = (uint16_t)((val->threshold_val * 256U) +
                                    (uint16_t)threshold[0]);

    val->reset = cfg.rst_sleepcnt;
    val->enable = cfg.enable_sleepcnt;

    switch (cfg.tick_sel)
    {
      case 0U:
        val->tick_sel = IIS3DWB30IS_SLP_TICK_SLOW;
        break;

      case 1U:
        val->tick_sel = IIS3DWB30IS_SLP_TICK_FAST;
        break;

      default:
        val->tick_sel = IIS3DWB30IS_SLP_TICK_SLOW;
        break;
    }
  }

  return ret;
}

/**
  * @brief  SLEEPCNT time.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      tiime (uint16_t)
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_sleepcnt_time(const stmdev_ctx_t *ctx, uint16_t val)
{
  const uint8_t *valp = (const uint8_t *)&val;
  int32_t ret;

  ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_SLEEPCNT_TIME_L, valp, 2);

  return ret;
}

/**
  * @brief  SLEEPCNT time.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      tiime (uint16_t)
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_sleepcnt_time(const stmdev_ctx_t *ctx, uint16_t *val)
{
  uint8_t buf[2];
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_SLEEPCNT_TIME_L, buf, 2);

  *val = (uint16_t)((uint16_t)buf[0] |
                    (((uint16_t)buf[1] & 0x7FU) * 256U));

  return ret;
}

/**
  * @brief  Set Trigger from UI.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      0: trigger OFF - 1: trigger ON
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_burst_ui_trigger(const stmdev_ctx_t *ctx, uint8_t val)
{
  iis3dwb30is_ctrl3_t ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);
  ctrl3.burst_force_trg = val & 0x1U;
  ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_CTRL3, (uint8_t *)&ctrl3, 1);

  return ret;
}

/**
  * @}
  *
  */

/**
  * @brief  Configure PLL control.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_pll_ctrl_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_pll_ctrl(const stmdev_ctx_t *ctx, iis3dwb30is_pll_ctrl_t val)
{
  iis3dwb30is_pll_ctrl_1_t pll_ctrl1;
  iis3dwb30is_pll_ctrl_2_t pll_ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_PLL_CTRL_1, (uint8_t *)&pll_ctrl1, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_PLL_CTRL_2, (uint8_t *)&pll_ctrl2, 1);
  if (ret == 0)
  {
    pll_ctrl1.osc_ext_sel  = (uint8_t)val.osc_ext_sel & 0x01U;
    pll_ctrl1.ref_div      = (uint8_t)val.ref_div & 0x07U;
    pll_ctrl2.pll_div      = val.pll_div;
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_PLL_CTRL_1, (uint8_t *)&pll_ctrl1, 1);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_PLL_CTRL_2, (uint8_t *)&pll_ctrl2, 1);
  }

  return ret;
}

/**
  * @brief  Configure PLL control.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pointer to iis3dwb30is_pll_ctrl_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_pll_ctrl(const stmdev_ctx_t *ctx, iis3dwb30is_pll_ctrl_t *val)
{
  iis3dwb30is_pll_ctrl_1_t pll_ctrl1;
  iis3dwb30is_pll_ctrl_2_t pll_ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_PLL_CTRL_1, (uint8_t *)&pll_ctrl1, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_PLL_CTRL_2, (uint8_t *)&pll_ctrl2, 1);
  if (ret != 0)
  {
    return ret;
  }

  val->pll_div = pll_ctrl2.pll_div;

  switch (pll_ctrl1.ref_div)
  {
    case 0U:
      val->ref_div = IIS3DWB30IS_PLL_NO_DIVIDER;
      break;

    case 1U:
      val->ref_div = IIS3DWB30IS_PLL_DIV_2;
      break;

    case 2U:
      val->ref_div = IIS3DWB30IS_PLL_DIV_4;
      break;

    case 3U:
      val->ref_div = IIS3DWB30IS_PLL_DIV_8;
      break;

    case 4U:
      val->ref_div = IIS3DWB30IS_PLL_DIV_16;
      break;

    case 5U:
      val->ref_div = IIS3DWB30IS_PLL_DIV_32;
      break;

    case 6U:
      val->ref_div = IIS3DWB30IS_PLL_DIV_64;
      break;

    case 7U:
      val->ref_div = IIS3DWB30IS_PLL_DIV_128;
      break;

    default:
      val->ref_div = IIS3DWB30IS_PLL_NO_DIVIDER;
      break;
  }

  switch (pll_ctrl1.osc_ext_sel)
  {
    case 0U:
      val->osc_ext_sel = IIS3DWB30IS_PLL_INTERNAL_CLOCK;
      break;

    case 1U:
      val->osc_ext_sel = IIS3DWB30IS_PLL_EXTERNAL_CLOCK;
      break;

    default:
      val->osc_ext_sel = IIS3DWB30IS_PLL_INTERNAL_CLOCK;
      break;
  }

  return ret;
}

/**
  * @}
  *
  */

/**
  * @brief  Enables pulsed data-ready mode.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      DRDY_LEVEL, DRDY_PULSED,
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_data_ready_mode(const stmdev_ctx_t *ctx, iis3dwb30is_data_ready_mode_t val)
{
  iis3dwb30is_int_ctrl1_t int_ctrl1;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_INT_CTRL1, (uint8_t *)&int_ctrl1, 1);

  if (ret == 0)
  {
    int_ctrl1.pulsed_dataready = ((uint8_t)val & 0x1U);
    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_INT_CTRL1, (uint8_t *)&int_ctrl1, 1);
  }

  return ret;
}

/**
  * @brief  Enables pulsed data-ready mode.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      DRDY_LATCHED, DRDY_PULSED,
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_data_ready_mode(const stmdev_ctx_t *ctx, iis3dwb30is_data_ready_mode_t *val)
{
  iis3dwb30is_int_ctrl1_t int_ctrl1;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_INT_CTRL1, (uint8_t *)&int_ctrl1, 1);

  if (ret == 0)
  {
    switch (int_ctrl1.pulsed_dataready)
    {
      case 0U:
        *val = IIS3DWB30IS_DRDY_LEVEL;
        break;

      case 1U:
        *val = IIS3DWB30IS_DRDY_PULSED;
        break;

      default:
        *val = IIS3DWB30IS_DRDY_LEVEL;
        break;
    }
  }

  return ret;
}

/**
  * @brief  Configure interrupt routing on INT1 pin.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_pin_int_route_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_pin_int1_route(const stmdev_ctx_t *ctx,
                                       iis3dwb30is_pin_int_route_t val)
{
  iis3dwb30is_int_ctrl1_t int_ctrl1 = { 0 };
  iis3dwb30is_int_ctrl2_t int_ctrl2 = { 0 };
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_INT_CTRL1, (uint8_t *)&int_ctrl1, 1);
  if (ret == 0)
  {
    int_ctrl1.int1_boot        = val.boot;
    int_ctrl1.int1_drdy_temp   = val.drdy_temp;
    int_ctrl2.int1_drdy_xl     = val.drdy_xl;
    int_ctrl2.int1_ext_trig    = val.ext_trig;
    int_ctrl2.int1_fifo_th     = val.fifo_th;
    int_ctrl2.int1_fifo_ovr    = val.fifo_ovr;
    int_ctrl2.int1_fifo_full   = val.fifo_full;
    int_ctrl2.int1_counter_bdr = val.counter_bdr;
    int_ctrl2.int1_sleepcnt    = val.sleep_cnt;

    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_INT_CTRL1, (uint8_t *)&int_ctrl1, 1);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_INT_CTRL2, (uint8_t *)&int_ctrl2, 1);
  }

  return ret;
}

/**
  * @brief  Configure interrupt routing on INT1 pin.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pinter to iis3dwb30is_pin_int_route_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_pin_int1_route(const stmdev_ctx_t *ctx,
                                       iis3dwb30is_pin_int_route_t *val)
{
  iis3dwb30is_int_ctrl1_t int_ctrl1;
  iis3dwb30is_int_ctrl2_t int_ctrl2;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_INT_CTRL1, (uint8_t *)&int_ctrl1, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_INT_CTRL2, (uint8_t *)&int_ctrl2, 1);
  if (ret == 0)
  {
    val->boot       = int_ctrl1.int1_boot;
    val->drdy_temp  = int_ctrl1.int1_drdy_temp;
    val->drdy_xl    = int_ctrl2.int1_drdy_xl;
    val->ext_trig   = int_ctrl2.int1_ext_trig;
    val->fifo_th    = int_ctrl2.int1_fifo_th;
    val->fifo_ovr   = int_ctrl2.int1_fifo_ovr;
    val->fifo_full  = int_ctrl2.int1_fifo_full;
    val->sleep_cnt  = int_ctrl2.int1_sleepcnt;
    val->counter_bdr  = int_ctrl2.int1_counter_bdr;
  }

  return ret;
}

/**
  * @brief  Configure interrupt routing on INT2 pin.[set]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      iis3dwb30is_pin_int_route_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_set_pin_int2_route(const stmdev_ctx_t *ctx,
                                       iis3dwb30is_pin_int_route_t val)
{
  iis3dwb30is_int_ctrl1_t int_ctrl1 = { 0 };
  iis3dwb30is_int_ctrl3_t int_ctrl3 = { 0 };
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_INT_CTRL1, (uint8_t *)&int_ctrl1, 1);
  if (ret == 0)
  {
    int_ctrl1.int2_drdy_temp   = val.drdy_temp;
    int_ctrl1.int2_sleep_ispu  = val.sleep_ispu;
    int_ctrl1.int2_on_int1     = val.int2_on_int1;
    int_ctrl3.int2_drdy_xl     = val.drdy_xl;
    int_ctrl3.int2_fifo_th     = val.fifo_th;
    int_ctrl3.int2_fifo_ovr    = val.fifo_ovr;
    int_ctrl3.int2_fifo_full   = val.fifo_full;
    int_ctrl3.int2_counter_bdr = val.counter_bdr;
    int_ctrl3.int2_sleepcnt    = val.sleep_cnt;

    ret = iis3dwb30is_write_reg(ctx, IIS3DWB30IS_INT_CTRL1, (uint8_t *)&int_ctrl1, 1);
    ret += iis3dwb30is_write_reg(ctx, IIS3DWB30IS_INT_CTRL3, (uint8_t *)&int_ctrl3, 1);
  }

  return ret;
}

/**
  * @brief  Configure interrupt routing on INT2 pin.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pinter to iis3dwb30is_pin_int_route_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_pin_int2_route(const stmdev_ctx_t *ctx,
                                       iis3dwb30is_pin_int_route_t *val)
{
  iis3dwb30is_int_ctrl1_t int_ctrl1;
  iis3dwb30is_int_ctrl3_t int_ctrl3;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_INT_CTRL1, (uint8_t *)&int_ctrl1, 1);
  ret += iis3dwb30is_read_reg(ctx, IIS3DWB30IS_INT_CTRL3, (uint8_t *)&int_ctrl3, 1);
  if (ret == 0)
  {
    val->drdy_temp  = int_ctrl1.int2_drdy_temp;
    val->sleep_ispu = int_ctrl1.int2_sleep_ispu;
    val->int2_on_int1   = int_ctrl1.int2_on_int1;
    val->drdy_xl    = int_ctrl3.int2_drdy_xl;
    val->fifo_th    = int_ctrl3.int2_fifo_th;
    val->fifo_ovr   = int_ctrl3.int2_fifo_ovr;
    val->fifo_full  = int_ctrl3.int2_fifo_full;
    val->sleep_cnt  = int_ctrl3.int2_sleepcnt;
    val->counter_bdr  = int_ctrl3.int2_counter_bdr;
  }

  return ret;
}

/**
  * @brief  return data ready status flag.[get]
  *
  * @param  ctx      read / write interface definitions
  * @param  val      pinter to iis3dwb30is_data_ready_t
  * @retval          interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t iis3dwb30is_get_data_ready(const stmdev_ctx_t *ctx, iis3dwb30is_data_ready_t *val)
{
  iis3dwb30is_status_reg_t status;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_STATUS_REG, (uint8_t *)&status, 1);
  val->drdy_xl   = status.xlda;
  val->drdy_temp = status.tda;
  val->ext_trig_ia = status.ext_trig_ia;
  val->sleepcnt_ia = status.sleepcnt_ia;
  val->timestamp_endcount = status.timestamp_endcount;
  val->ispu_ia = status.ispu_ia;

  return ret;
}

/**
  * @brief  Temperature data output register (r).
  *         L and H registers together express a 16-bit word in two’s
  *         complement.[get]
  *
  * @param  ctx    Read / write interface definitions.(ptr)
  * @param  val    Buffer that stores data read
  * @retval        Interface status (MANDATORY: return 0 -> no Error).
  *
  */
int32_t iis3dwb30is_get_temperature_raw(const stmdev_ctx_t *ctx, int16_t *val)
{
  uint8_t buff[2];

  const int32_t ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_OUT_TEMP_L, buff, 2);
  *val = (int16_t)buff[1];
  *val = (int16_t)((*val * 256) + (int16_t)buff[0]);

  return ret;
}

/**
  * @brief  Linear acceleration output register. The value is expressed as a
  *         16-bit word in two's complement.[get]
  *
  * @param  ctx    Read / write interface definitions.(ptr)
  * @param  val    Buffer that stores data read
  * @retval        Interface status (MANDATORY: return 0 -> no Error).
  *
  */

int32_t iis3dwb30is_get_acceleration_16b_raw(const stmdev_ctx_t *ctx,
                                             int16_t *val)
{
  uint8_t buff[6];
  uint8_t i;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_OUTX_L_A, buff, 6U);

  if (ret == 0)
  {
    for (i = 0U; i < 3U; i++)
    {
      val[i] = iis3dwb30is_decode_le_i16(
                 buff[2U * i],
                 buff[2U * i + 1U]);
    }
  }

  return ret;
}

/**
  * @brief  Linear acceleration output register. The value is expressed as a
  *         20-bit word in two's complement.[get]
  *
  * @param  ctx    Read / write interface definitions.(ptr)
  * @param  val    Buffer that stores data read
  * @retval        Interface status (MANDATORY: return 0 -> no Error).
  *
  */
int32_t iis3dwb30is_get_acceleration_raw(const stmdev_ctx_t *ctx, int32_t *val)
{
  uint8_t buff[12];
  uint8_t i;
  int32_t ret;

  ret = iis3dwb30is_read_reg(ctx, IIS3DWB30IS_OUTX_L_A, buff, 12);
  for (i = 0U; i < 3U; i++)
  {
    val[i] = (int32_t)buff[4U * i + 3U];
    val[i] = (val[i] * 256) + (int32_t)buff[4U * i + 2U];
    val[i] = (val[i] * 256) + (int32_t)buff[4U * i + 1U];
    val[i] = (val[i] * 256) + (int32_t)buff[4U * i];
  }

  return ret;
}

/**
  * @}
  *
  */
