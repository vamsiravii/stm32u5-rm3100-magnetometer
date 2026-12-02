/**
 * @file    rm3100_hal_callbacks.c
 * @brief   Forwards the HAL I2C completion and error callbacks to the
 *          non-blocking RM3100 driver.
 *
 * The HAL calls these when an interrupt-driven I2C transfer ends. Each
 * forwarding call returns true if the transfer belonged to an RM3100.
 *
 * Only one definition of each HAL callback may exist in the project. If
 * another driver on any I2C bus also needs them (for example when this
 * project is combined with the BMI088 code), delete this file and call the
 * RM3100_I2C_xxxCallback() functions from your own HAL callbacks, passing
 * the transfer on to the other driver when they return false.
 */

#include "rm3100.h"

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    (void)RM3100_I2C_TxCpltCallback(hi2c);
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    (void)RM3100_I2C_RxCpltCallback(hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    (void)RM3100_I2C_ErrorCallback(hi2c);
}
