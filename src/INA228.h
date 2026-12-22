#pragma once
#include <Arduino.h>
#include <Wire.h>

/*
Конструктор:
    INA228 ina228(Сопротивление шунта, Максимальный ожидаемый ток, Адрес на шине I2C)

    INA228 ina228;                       // Стандартные значения (0.005 Ом, 10 А, адрес 0x40)
    INA228 ina228(0x41);                 // Адрес 0x41, остальное по умолчанию
    INA228 ina228(0.01f, 20.0f, 0x42);   // Шунт 0.01 Ом, ток 20 А, адрес 0x42

Методы:
    bool begin();                        // Инициализация (возвращает false при ошибке)
    bool begin(SDA, SCL);                // Для ESP8266/ESP32

    void setAveraging(avg);              // Усреднение (INA228_AVG_X1...X1024)
    void setConvTime(ch, time);          // Время выборки канала (INA228_VBUS/INA228_VSHUNT/INA228_VTEMP)

    float getShuntVoltage();             // Напряжение на шунте (В)
    float getVoltage();                  // Напряжение шины (В)
    float getCurrent();                  // Ток (А)
    float getPower();                    // Мощность (Вт)
    float getTemperature();              // Температура кристалла (°C)

    // Аппаратное накопление (считает сам чип, не зависит от джиттера loop):
    double getEnergy();                  // Накопленная энергия (Дж)
    double getCharge();                  // Накопленный заряд (Кл = А*с)
    void resetAccumulator();             // Сброс накопителей ENERGY/CHARGE

    uint16_t getManufacturerId();        // 0x5449 ("TI")
    uint16_t getDeviceId();              // die ID 0x228 в битах 15:4

    Версия 1.0 для INA228 (20-битный АЦП, шина до 85 В, аппаратное накопление)
*/

/* Public-определения */
#define INA228_VBUS   0   // Канал напряжения шины
#define INA228_VSHUNT 1   // Канал напряжения шунта
#define INA228_VTEMP  2   // Канал температуры

#define INA228_CONV_50US   0b000  // Время выборки
#define INA228_CONV_84US   0b001
#define INA228_CONV_150US  0b010
#define INA228_CONV_280US  0b011
#define INA228_CONV_540US  0b100
#define INA228_CONV_1052US 0b101
#define INA228_CONV_2074US 0b110
#define INA228_CONV_4120US 0b111

#define INA228_AVG_X1     0b000  // Усреднение
#define INA228_AVG_X4     0b001
#define INA228_AVG_X16    0b010
#define INA228_AVG_X64    0b011
#define INA228_AVG_X128   0b100
#define INA228_AVG_X256   0b101
#define INA228_AVG_X512   0b110
#define INA228_AVG_X1024  0b111

/* Private-определения (см. TI INA228 datasheet, SBVS323) */
#define INA228_CFG_REG_ADDR       0x00  // CONFIG (ADCRANGE, биты 4-3... resets)
#define INA228_ADC_REG_ADDR       0x01  // ADC_CONFIG (mode, VSHCT, VBUSCT, VTCT, AVG)
#define INA228_SHUNT_CAL_REG_ADDR 0x02  // SHUNT_CAL
#define INA228_TEMP_COEFF_REG     0x03  // SHUNT_TEMPCO
#define INA228_SHUNT_REG_ADDR     0x04  // VSHUNT (20 бит, знаковый)
#define INA228_VBUS_REG_ADDR      0x05  // VBUS (20 бит, беззнаковый)
#define INA228_TEMP_REG_ADDR      0x06  // DIETEMP (16 бит)
#define INA228_CUR_REG_ADDR       0x07  // CURRENT (20 бит, знаковый)
#define INA228_POWER_REG_ADDR     0x08  // POWER (24 бит, беззнаковый)
#define INA228_ENERGY_REG_ADDR    0x09  // ENERGY (40 бит, беззнаковый)
#define INA228_CHARGE_REG_ADDR    0x0A  // CHARGE (40 бит, знаковый)
#define INA228_DIAG_ALERT_REG     0x0B  // DIAG_ALERT (флаги MEMSTAT, CNVR, OVF...)
#define INA228_MANUFACTURER_ID    0x3E  // 0x5449 ("TI")
#define INA228_DEVICE_ID          0x3F  // die ID 0x228 << 4 | revision

class INA228 {
public:
    INA228(const float r_shunt = 0.005f, const float i_max = 10.0f,
           const uint8_t address = 0x40)
        : _r_shunt(r_shunt), _i_max(i_max), _iic_address(address) {}

    INA228(const uint8_t address)
        : _r_shunt(0.005f), _i_max(10.0f), _iic_address(address) {}

    // Инициализация
    bool begin(int sda = -1, int scl = -1) {
#if defined(ESP32) || defined(ESP8266)
        if (sda >= 0 && scl >= 0) Wire.begin(sda, scl);
        else Wire.begin();
#else
        Wire.begin();
#endif
        if (!testConnection()) return false;

        // Сброс чипа: бит 15 CONFIG
        writeRegister(INA228_CFG_REG_ADDR, 0x8000);
        delayMicroseconds(100);  // время на внутренний сброс

        // Continuous mode: шунт + шина + температура, как у INA226/231 по умолчанию.
        // Фоновое измерение: чип сам циклически конвертирует, чтение регистров не блокирует.
        writeRegister(INA228_ADC_REG_ADDR,
                      INA228_MODE_CONT | (INA228_CONV_1052US << 9) | (INA228_CONV_1052US << 6)
                          | (INA228_CONV_1052US << 3) | INA228_AVG_X4);

        calibrate();
        return true;
    }

    void setAveraging(uint8_t avg) {
        uint16_t cfg = readRegister(INA228_ADC_REG_ADDR) & ~(0b111 << 0);
        writeRegister(INA228_ADC_REG_ADDR, cfg | (avg << 0));
    }

    void setConvTime(uint8_t ch, uint8_t time) {
        uint8_t shift = (ch == INA228_VSHUNT) ? 9 : (ch == INA228_VBUS) ? 6 : 3;
        uint16_t cfg = readRegister(INA228_ADC_REG_ADDR) & ~(0b111 << shift);
        writeRegister(INA228_ADC_REG_ADDR, cfg | (time << shift));
    }

    float getShuntVoltage() {
        int32_t value = readRegister20(INA228_SHUNT_REG_ADDR);  // 20 бит, знаковый
        return value * 312.5e-9f;                               // 312.5 нВ/LSB (ADCRANGE=0)
    }

    float getVoltage() {
        int32_t value = readRegister20(INA228_VBUS_REG_ADDR);   // 20 бит, фактически беззнаковый
        return value * 195.3125e-6f;                            // 195.3125 мкВ/LSB
    }

    float getCurrent() {
        int32_t value = readRegister20(INA228_CUR_REG_ADDR);
        return value * _current_lsb;
    }

    float getPower() {
        // POWER — 24 бита, беззнаковый; LSB мощности = 3.2 * current_lsb (см. доку INA228, стр. 31)
        uint32_t value = readRegister24(INA228_POWER_REG_ADDR);
        return value * _power_lsb;
    }

    float getTemperature() {
        uint16_t value = readRegister(INA228_TEMP_REG_ADDR);
        return value * 7.8125e-3f;  // 7.8125 м°C/LSB => °C
    }

    // Аппаратное накопление: чип интегрирует мощность/заряд сам (40-битные регистры).
    // Не зависит от таймингов loop/WiFi — в отличие от программного суммирования.
    double getEnergy() {
        double value = readRegister40(INA228_ENERGY_REG_ADDR);
        // Энергия (Дж): LSB_энергии = 16 * 3.2 * current_lsb (см. доку INA228)
        return value * 51.2 * _current_lsb;
    }

    double getCharge() {
        double value = readRegister40Signed(INA228_CHARGE_REG_ADDR);
        // Заряд (Кл): LSB_заряда = current_lsb (см. доку INA228)
        return value * _current_lsb;
    }

    void resetAccumulator() {
        // RSTACC — бит 14 CONFIG (0x4000): сброс регистров накопления ENERGY/CHARGE.
        // Установка бита самоочищается: чип выполняет сброс и возвращает бит в 0.
        writeRegister(INA228_CFG_REG_ADDR, readRegister(INA228_CFG_REG_ADDR) | 0x4000);
    }

    uint16_t getManufacturerId() {
        return readRegister(INA228_MANUFACTURER_ID);
    }

    uint16_t getDeviceId() {
        return readRegister(INA228_DEVICE_ID);
    }

private:
    const float _r_shunt;
    const float _i_max;
    const uint8_t _iic_address;

    float _current_lsb = 0;
    float _power_lsb = 0;
    uint16_t _cal_value = 0;

    static constexpr uint8_t INA228_MODE_CONT = 0x0B;  // continuous bus+shunt; темп. обновляется при каждой выборке шунта

    void writeRegister(uint8_t addr, uint16_t data) {
        Wire.beginTransmission(_iic_address);
        Wire.write(addr);
        Wire.write(highByte(data));
        Wire.write(lowByte(data));
        Wire.endTransmission();
    }

    // Чтение 16-битного регистра
    uint16_t readRegister(uint8_t addr) {
        Wire.beginTransmission(_iic_address);
        Wire.write(addr);
        Wire.endTransmission();
        Wire.requestFrom(_iic_address, (uint8_t)2);
        return ((uint16_t)Wire.read() << 8) | Wire.read();
    }

    // Чтение 20-битного регистра (3 байта, старшие 4 бита — reserved)
    int32_t readRegister20(uint8_t addr) {
        Wire.beginTransmission(_iic_address);
        Wire.write(addr);
        Wire.endTransmission();
        Wire.requestFrom(_iic_address, (uint8_t)3);
        int32_t value = ((uint32_t)Wire.read() << 16) | ((uint32_t)Wire.read() << 8) | Wire.read();
        value >>= 4;              // убрать reserved биты
        if (value & 0x00080000) { // знаковое расширение 20 -> 32 бит
            value |= 0xFFF00000;
        }
        return value;
    }

    // Чтение 24-битного регистра (3 байта, беззнаковый)
    uint32_t readRegister24(uint8_t addr) {
        Wire.beginTransmission(_iic_address);
        Wire.write(addr);
        Wire.endTransmission();
        Wire.requestFrom(_iic_address, (uint8_t)3);
        return ((uint32_t)Wire.read() << 16) | ((uint32_t)Wire.read() << 8) | Wire.read();
    }

    // Чтение 40-битного регистра (5 байт, беззнаковый), в double
    double readRegister40(uint8_t addr) {
        Wire.beginTransmission(_iic_address);
        Wire.write(addr);
        Wire.endTransmission();
        Wire.requestFrom(_iic_address, (uint8_t)5);
        double value = 0;
        for (uint8_t i = 0; i < 5; i++) {
            value = value * 256.0 + Wire.read();
        }
        return value;
    }

    // Чтение 40-битного регистра (5 байт, знаковый), в double
    double readRegister40Signed(uint8_t addr) {
        Wire.beginTransmission(_iic_address);
        Wire.write(addr);
        Wire.endTransmission();
        Wire.requestFrom(_iic_address, (uint8_t)5);
        uint8_t bytes[5];
        for (uint8_t i = 0; i < 5; i++) {
            bytes[i] = Wire.read();
        }
        bool negative = bytes[0] & 0x80;
        double value = negative ? -(double)(1ULL << 40) : 0.0;
        for (uint8_t i = 0; i < 5; i++) {
            value += (double)bytes[i] * pow(256.0, 4 - i);
        }
        return value;
    }

    bool testConnection() {
        Wire.beginTransmission(_iic_address);
        return (Wire.endTransmission() == 0);
    }

    void calibrate() {
        // current_lsb = max_expected_current / 2^19 (20-битный АЦП, см. доку INA228)
        _current_lsb = _i_max / 524288.0f;
        // LSB мощности = 3.2 * current_lsb (константа чипа, см. доку INA228, стр. 31)
        _power_lsb = _current_lsb * 3.2f;
        // SHUNT_CAL = 13107.2e6 * current_lsb * r_shunt (ADCRANGE=0, см. доку INA228)
        _cal_value = (uint16_t)trunc(13107.2e6f * _current_lsb * _r_shunt);
        writeRegister(INA228_SHUNT_CAL_REG_ADDR, _cal_value);
    }
};
