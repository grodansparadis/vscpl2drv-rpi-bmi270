// bmi270sensor.cpp
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman and contributors, the VSCP Project
// <info@vscp.org>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
// ----------------------------------------------------------------------------
//
//  The chip file of the BMI270 driver: the BMI270 with Bosch's BMI270 Sensor
//  API (github.com/boschsensortec/BMI270_SensorAPI), and its simulated
//  sensor. See imusensor.h.
//

#include <cmath>
#include <vector>

#include <stdio.h>
#include <string.h>

#include "bmi270.h"
#include "imusensor.h"

#define BMI270_CHIP 1 // The driver's only chip

// Bytes in one write of the configuration file (even; the I2C and SPI
// buses of Linux take it)
#define BMI270_RW_LEN 32

// Temperature: 23 °C + value / 512, 0x8000 when there is none
#define BMI270_TEMPERATURE_INVALID (-32768)

// The sensors that are on in PWR_CTRL
#define BMI270_PWR_CTRL_ON (BMI2_ACC_EN_MASK | BMI2_GYR_EN_MASK | BMI2_TEMP_EN_MASK)

// INTERNAL_STATUS message: initialized, or an error in the configuration
#define BMI270_STATUS_INIT_OK  0x01
#define BMI270_STATUS_INIT_ERR 0x02

static const int g_accelRanges[] = { 2, 4, 8, 16 };

// A description of a Bosch API error
static std::string
fmtError(const char *what, int8_t rslt)
{
  switch (rslt) {
    case BMI2_E_COM_FAIL:
      return IMU_NO_ANSWER;
    case BMI2_E_DEV_NOT_FOUND:
      return "is not a BMI270";
    case BMI2_E_CONFIG_LOAD:
      return "did not take its configuration file (INTERNAL_STATUS is not 'initialized')";
    case BMI2_E_ACC_INVALID_CFG:
    case BMI2_E_GYRO_INVALID_CFG:
    case BMI2_E_ACC_GYR_INVALID_CFG:
      return "refused the data rate, filter or range";
    default: {
      char buf[80];
      snprintf(buf, sizeof(buf), "failed in the %s (Bosch API error %d)", what, rslt);
      return buf;
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// CBmi270
//

class CBmi270 : public CImu {

public:
  CBmi270(void)
    : CImu(BMI270_CHIP)
  {
    memset(&m_dev, 0, sizeof(m_dev));
    m_simInitPos = 0;
  }

  bool init(const imu_settings_t &settings, std::string &errmsg);
  bool readData(imu_data_t &data);

  /*!
    @brief Read the chip id without the Bosch API
    @return true if the chip answered
  */
  bool readChipId(uint8_t &id);

protected:
  void simReset(void);
  void simData(int bus);
  void simWriteReg(int bus, uint8_t reg, uint8_t value);
  bool simStepsPast(int bus, uint8_t reg) const { return (void) bus, BMI2_INIT_DATA_ADDR != reg; }

private:
  // The bus functions of the Bosch API (intf_ptr is the sensor)
  static BMI2_INTF_RETURN_TYPE apiRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr);
  static BMI2_INTF_RETURN_TYPE apiWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr);
  static void apiDelay(uint32_t period, void *intf_ptr);

  struct bmi2_dev m_dev; // The Bosch API's device

  // Simulated sensor: the configuration file written to INIT_DATA
  std::vector<uint8_t> m_simInit;
  std::vector<bool> m_simInitWritten;
  size_t m_simInitPos;
};

///////////////////////////////////////////////////////////////////////////////
// Chip information
//

bool
CImu::chipFromName(const std::string &name, int &chip)
{
  std::string lower;
  for (char c : name) {
    lower += static_cast<char>(tolower(static_cast<unsigned char>(c)));
  }
  if ("auto" == lower) {
    chip = IMU_CHIP_AUTO;
    return true;
  }
  if ("bmi270" == lower) {
    chip = BMI270_CHIP;
    return true;
  }
  return false;
}

const char *
CImu::chipName(int chip)
{
  return (BMI270_CHIP == chip) ? "BMI270" : "unknown chip";
}

const char *
CImu::chipNames(void)
{
  return "auto or bmi270";
}

const char *
CImu::chipList(void)
{
  return "BMI270";
}

bool
CImu::isValidAccelRange(int range)
{
  for (int r : g_accelRanges) {
    if (r == range) {
      return true;
    }
  }
  return false;
}

const char *
CImu::accelRanges(void)
{
  return "2, 4, 8 or 16";
}

uint8_t
CImu::defaultAddress(int /*chip*/)
{
  return BMI2_I2C_PRIM_ADDR;
}

uint8_t
CImu::defaultGyroAddress(int /*chip*/)
{
  return 0;
}

bool
CImu::hasGyroBus(void)
{
  return false;
}

std::vector<std::pair<uint8_t, uint8_t>>
CImu::autodetectAddresses(void)
{
  return { { BMI2_I2C_PRIM_ADDR, 0 }, { BMI2_I2C_SEC_ADDR, 0 } };
}

CImu *
CImu::newChip(int /*chip*/)
{
  return new CBmi270();
}

int
CImu::simDefaultChip(void)
{
  return BMI270_CHIP;
}

bool
CImu::probe(const imu_where_t &where, uint32_t spiSpeed, int &chip, uint8_t &id, std::string &errmsg)
{
  CBmi270 sensor;
  chip = IMU_CHIP_AUTO;
  if (!sensor.openBus(where, spiSpeed, errmsg)) {
    return false;
  }
  if (!sensor.readChipId(id)) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  if (BMI270_CHIP_ID == id) {
    chip = BMI270_CHIP;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// Bus functions of the Bosch API
//

BMI2_INTF_RETURN_TYPE
CBmi270::apiRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  CBmi270 *p = static_cast<CBmi270 *>(intf_ptr);
  return (NULL == p) ? -1 : p->busRead(IMU_BUS_MAIN, reg, pdata, len);
}

BMI2_INTF_RETURN_TYPE
CBmi270::apiWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  CBmi270 *p = static_cast<CBmi270 *>(intf_ptr);
  return (NULL == p) ? -1 : p->busWrite(IMU_BUS_MAIN, reg, pdata, len);
}

void
CBmi270::apiDelay(uint32_t period, void *intf_ptr)
{
  CBmi270 *p = static_cast<CBmi270 *>(intf_ptr);
  if (NULL != p) {
    p->busDelayUs(period);
  }
}

///////////////////////////////////////////////////////////////////////////////
// readChipId
//

bool
CBmi270::readChipId(uint8_t &id)
{
  id = 0;
  if (isSpi()) {
    // A rising edge of the chip select puts the chip in SPI mode: a first
    // read. On SPI a read gives a dummy byte first.
    uint8_t buf[2] = { 0, 0 };
    busRead(IMU_BUS_MAIN, 0x80 | BMI2_CHIP_ID_ADDR, buf, 2);
    if (0 != busRead(IMU_BUS_MAIN, 0x80 | BMI2_CHIP_ID_ADDR, buf, 2)) {
      return false;
    }
    id = buf[1];
    return true;
  }
  return 0 == busRead(IMU_BUS_MAIN, BMI2_CHIP_ID_ADDR, &id, 1);
}

///////////////////////////////////////////////////////////////////////////////
// init
//

bool
CBmi270::init(const imu_settings_t &settings, std::string &errmsg)
{
  m_bInitialized = false;
  if (!m_bOpen) {
    errmsg = "is not open";
    return false;
  }

  uint8_t id = 0;
  if (!readChipId(id)) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  if (BMI270_CHIP_ID != id) {
    char buf[80];
    snprintf(buf, sizeof(buf), "chip id is 0x%02X, not 0x%02X: not a BMI270", id, BMI270_CHIP_ID);
    errmsg = buf;
    return false;
  }

  memset(&m_dev, 0, sizeof(m_dev));
  m_dev.intf           = isSpi() ? BMI2_SPI_INTF : BMI2_I2C_INTF;
  m_dev.intf_ptr       = this;
  m_dev.read           = apiRead;
  m_dev.write          = apiWrite;
  m_dev.delay_us       = apiDelay;
  m_dev.read_write_len = BMI270_RW_LEN;

  // Resets the chip and writes its configuration file
  int8_t rslt = bmi270_init(&m_dev);
  if (BMI2_OK != rslt) {
    errmsg = fmtError("init", rslt);
    return false;
  }

  // 100 Hz, normal filter, high performance
  int range = pickRange(settings.accelRange, g_accelRanges, 4);
  struct bmi2_sens_config config[2];
  memset(config, 0, sizeof(config));
  config[0].type = BMI2_ACCEL;
  config[1].type = BMI2_GYRO;
  rslt           = bmi270_get_sensor_config(config, 2, &m_dev);
  if (BMI2_OK != rslt) {
    errmsg = fmtError("configuration", rslt);
    return false;
  }
  config[0].cfg.acc.odr         = BMI2_ACC_ODR_100HZ;
  config[0].cfg.acc.bwp         = BMI2_ACC_NORMAL_AVG4;
  config[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
  config[0].cfg.acc.range       = (2 == range)   ? BMI2_ACC_RANGE_2G
                                  : (4 == range) ? BMI2_ACC_RANGE_4G
                                  : (8 == range) ? BMI2_ACC_RANGE_8G
                                                 : BMI2_ACC_RANGE_16G;
  config[1].cfg.gyr.odr         = BMI2_GYR_ODR_100HZ;
  config[1].cfg.gyr.bwp         = BMI2_GYR_NORMAL_MODE;
  config[1].cfg.gyr.noise_perf  = BMI2_PERF_OPT_MODE;
  config[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
  config[1].cfg.gyr.range       = (125 == settings.gyroRange)    ? BMI2_GYR_RANGE_125
                                  : (250 == settings.gyroRange)  ? BMI2_GYR_RANGE_250
                                  : (500 == settings.gyroRange)  ? BMI2_GYR_RANGE_500
                                  : (1000 == settings.gyroRange) ? BMI2_GYR_RANGE_1000
                                                                 : BMI2_GYR_RANGE_2000;
  rslt                          = bmi270_set_sensor_config(config, 2, &m_dev);
  if (BMI2_OK != rslt) {
    errmsg = fmtError("configuration", rslt);
    return false;
  }

  // Accelerometer, gyroscope and temperature on, and the chip in normal
  // mode (no advanced power save: it measures all the time)
  const uint8_t sensors[3] = { BMI2_ACCEL, BMI2_GYRO, BMI2_TEMP };
  rslt                     = bmi270_sensor_enable(sensors, 3, &m_dev);
  if (BMI2_OK == rslt) {
    rslt = bmi2_set_adv_power_save(BMI2_DISABLE, &m_dev);
  }
  if (BMI2_OK != rslt) {
    errmsg = fmtError("power mode", rslt);
    return false;
  }

  m_settings            = settings;
  m_settings.accelRange = range;
  m_settings.gyroRange  = isValidGyroRange(settings.gyroRange) ? settings.gyroRange : 2000;
  m_bInitialized        = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// readData
//

bool
CBmi270::readData(imu_data_t &data)
{
  memset(&data, 0, sizeof(data));
  if (!m_bInitialized) {
    return false;
  }

  // A chip that has been reset (a power dip) has its sensors off, and must
  // be set up again (with its configuration file)
  uint8_t pwr = 0;
  if ((BMI2_OK != bmi2_get_regs(BMI2_PWR_CTRL_ADDR, &pwr, 1, &m_dev)) ||
      (BMI270_PWR_CTRL_ON != (pwr & BMI270_PWR_CTRL_ON))) {
    return false;
  }

  struct bmi2_sens_data sd;
  memset(&sd, 0, sizeof(sd));
  if (BMI2_OK != bmi2_get_sensor_data(&sd, &m_dev)) {
    return false;
  }
  double a = m_settings.accelRange * IMU_G / 32768.0;
  double g = m_settings.gyroRange / 32768.0;
  data.ax  = sd.acc.x * a;
  data.ay  = sd.acc.y * a;
  data.az  = sd.acc.z * a;
  data.gx  = sd.gyr.x * g;
  data.gy  = sd.gyr.y * g;
  data.gz  = sd.gyr.z * g;

  int16_t raw = 0;
  if (BMI2_OK != bmi2_get_temperature_data(&raw, &m_dev)) {
    return false;
  }
  if (BMI270_TEMPERATURE_INVALID != raw) {
    data.bTemperature = true;
    data.temperature  = 23.0 + raw / 512.0;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// Simulated sensor
//
// The registers the Bosch API and readData() use. The configuration file
// written to INIT_DATA is kept: INTERNAL_STATUS is 'initialized' only if
// all of it was written, at the right places, when INIT_CTRL starts it.
// The accelerometer and gyroscope measure only then.
//

void
CBmi270::simReset(void)
{
  uint8_t *r = m_simRegs[IMU_BUS_MAIN];
  memset(r, 0, 256);
  r[BMI2_CHIP_ID_ADDR]      = BMI270_CHIP_ID;
  r[BMI2_ACC_CONF_ADDR]     = 0xA8; // 100 Hz, normal filter, high performance
  r[BMI2_ACC_CONF_ADDR + 1] = BMI2_ACC_RANGE_8G;
  r[BMI2_GYR_CONF_ADDR]     = 0xA9; // 200 Hz
  r[BMI2_GYR_CONF_ADDR + 1] = BMI2_GYR_RANGE_2000;
  r[BMI2_PWR_CONF_ADDR]     = 0x03; // Advanced power save
  m_simInit.clear();
  m_simInitWritten.clear();
  m_simInitPos = 0;
}

void
CBmi270::simWriteReg(int bus, uint8_t reg, uint8_t value)
{
  uint8_t *r = m_simRegs[bus & 1];
  switch (reg) {
    case BMI2_CMD_REG_ADDR:
      if (BMI2_SOFT_RESET_CMD == value) {
        simReset();
      }
      return;
    case BMI2_INIT_ADDR_0:
    case BMI2_INIT_ADDR_0 + 1:
      r[reg]       = value;
      m_simInitPos = 2 * ((r[BMI2_INIT_ADDR_0] & 0x0F) | (r[BMI2_INIT_ADDR_0 + 1] << 4));
      return;
    case BMI2_INIT_DATA_ADDR:
      // A data port: each byte goes to the next place of the file
      if (m_simInit.size() <= m_simInitPos) {
        m_simInit.resize(m_simInitPos + 1, 0);
        m_simInitWritten.resize(m_simInitPos + 1, false);
      }
      m_simInit[m_simInitPos]        = value;
      m_simInitWritten[m_simInitPos] = true;
      m_simInitPos++;
      return;
    case BMI2_INIT_CTRL_ADDR: {
      r[reg] = value;
      if (value & 1) {
        bool ok = (NULL != m_dev.config_file_ptr) && (m_simInit.size() == m_dev.config_size) &&
                  (0 == memcmp(m_simInit.data(), m_dev.config_file_ptr, m_dev.config_size));
        for (size_t i = 0; ok && (i < m_simInitWritten.size()); i++) {
          ok = m_simInitWritten[i];
        }
        r[BMI2_INTERNAL_STATUS_ADDR] = ok ? BMI270_STATUS_INIT_OK : BMI270_STATUS_INIT_ERR;
      }
      return;
    }
    default:
      break;
  }
  // The registers below the feature page are read only
  if (reg >= BMI2_FEAT_PAGE_ADDR) {
    r[reg] = value;
  }
}

void
CBmi270::simData(int bus)
{
  uint8_t *r                     = m_simRegs[bus & 1];
  bool bReady                    = (BMI270_STATUS_INIT_OK == (r[BMI2_INTERNAL_STATUS_ADDR] & 0x0F));
  bool accelOn                   = bReady && (r[BMI2_PWR_CTRL_ADDR] & BMI2_ACC_EN_MASK);
  bool gyroOn                    = bReady && (r[BMI2_PWR_CTRL_ADDR] & BMI2_GYR_EN_MASK);
  bool tempOn                    = r[BMI2_PWR_CTRL_ADDR] & BMI2_TEMP_EN_MASK;
  int accelRange                 = 2 << (r[BMI2_ACC_CONF_ADDR + 1] & 0x03);
  static const int gyroRanges[8] = { 2000, 1000, 500, 250, 125, 2000, 2000, 2000 };
  int gyroRange                  = gyroRanges[r[BMI2_GYR_CONF_ADDR + 1] & 0x07];

  for (int i = 0; i < 3; i++) {
    simPut16(bus,
             static_cast<uint8_t>(BMI2_ACC_X_LSB_ADDR + 2 * i),
             accelOn ? simCounts(m_simAccel[i], accelRange, 16) : 0);
    simPut16(bus,
             static_cast<uint8_t>(BMI2_GYR_X_LSB_ADDR + 2 * i),
             gyroOn ? simCounts(m_simGyro[i], gyroRange, 16) : 0);
  }
  r[BMI2_STATUS_ADDR] = static_cast<uint8_t>((accelOn ? BMI2_DRDY_ACC : 0) | (gyroOn ? BMI2_DRDY_GYR : 0));
  simPut16(bus,
           BMI2_TEMPERATURE_0_ADDR,
           tempOn ? static_cast<int32_t>(lround((m_simTemperature - 23.0) * 512.0)) : BMI270_TEMPERATURE_INVALID);
}
