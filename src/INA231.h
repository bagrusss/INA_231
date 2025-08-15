#ifndef _INA231_h
#define _INA231_h
#include <Arduino.h>
#include <Wire.h>

/*
Конструктор:
    INA231 ina231(Сопротивление шунта, Максимальный ожидаемый ток, Адрес на шине I2C, Версия чипа [A/B])

    INA231 ina231;                      // Стандартные значения (0.1 Ом, 0.8 А, адрес 0x40, версия A)
    INA231 ina231(0x41);                // Адрес 0x41, остальное по умолчанию
    INA231 ina231(0.05f, 1.5f, 0x41);   // Шунт 0.05 Ом, ток 1.5 А, адрес 0x41
    INA231 ina231(0.05f, 1.5f, 0x41, INA231_VARIANT_B); // Версия B (режим power-down при старте)

Методы:
    bool begin();                        // Инициализация (возвращает false при ошибке)
    bool begin(SCL, SDA);               // Для ESP8266/ESP32
    void powerDown(bool state);         // Режим энергосбережения (true - включен)
    void setAveraging(avg);             // Установка усреднения (INA231_AVG_X1...X1024)
    void setSampleTime(ch, time);       // Время выборки (INA231_VBUS/INA231_VSHUNT)
    
    float getShuntVoltage();            // Напряжение на шунте (В)
    float getVoltage();                 // Напряжение шины (В)
    float getCurrent();                 // Ток (А)
    float getPower();                   // Мощность (Вт)
    
    uint16_t getCalibration();          // Чтение калибровки
    void setCalibration(uint16_t cal);  // Запись калибровки
    void adjCalibration(int16_t adj);   // Корректировка калибровки

    Версия 1.0 для INA231 (аналог INA226 с улучшениями)
*/

/* Public-определения */
#define INA231_VBUS    true     // Канал напряжения шины
#define INA231_VSHUNT  false    // Канал напряжения шунта

#define INA231_VARIANT_A 0      // Версия A (старт в continuous mode)
#define INA231_VARIANT_B 1      // Версия B (старт в power-down)

#define INA231_CONV_140US  0b000  // Время выборки
#define INA231_CONV_204US  0b001
#define INA231_CONV_332US  0b010
#define INA231_CONV_588US  0b011
#define INA231_CONV_1100US 0b100
#define INA231_CONV_2116US 0b101
#define INA231_CONV_4156US 0b110
#define INA231_CONV_8244US 0b111

#define INA231_AVG_X1     0b000  // Усреднение
#define INA231_AVG_X4     0b001
#define INA231_AVG_X16    0b010
#define INA231_AVG_X64    0b011
#define INA231_AVG_X128   0b004
#define INA231_AVG_X256   0b101
#define INA231_AVG_X512   0b110
#define INA231_AVG_X1024  0b111

/* Private-определения */
#define INA231_CFG_REG_ADDR    0x00
#define INA231_SHUNT_REG_ADDR  0x01
#define INA231_VBUS_REG_ADDR   0x02
#define INA231_POWER_REG_ADDR  0x03
#define INA231_CUR_REG_ADDR    0x04
#define INA231_CAL_REG_ADDR    0x05
#define INA231_MASK_REG_ADDR   0x06
#define INA231_ALERT_REG_ADDR  0x07

class INA231 {
public:
    INA231(const float r_shunt = 0.1f, const float i_max = 0.8f, 
           const uint8_t address = 0x40, const uint8_t variant = INA231_VARIANT_A)
        : _r_shunt(r_shunt), _i_max(i_max), _iic_address(address), _variant(variant) {}

    INA231(const uint8_t address) 
        : _r_shunt(0.1f), _i_max(0.8f), _iic_address(address), _variant(INA231_VARIANT_A) {}

    // Инициализация
    bool begin(int sda = 0, int scl = 0) {
#if defined(ESP32) || defined(ESP8266)
        if (sda || scl) Wire.begin(sda, scl);
        else Wire.begin();
#else
        Wire.begin();
#endif
        if (!testConnection()) return false;
        
        // Для версии B - старт в power-down
        if (_variant == INA231_VARIANT_B) {
            writeRegister(INA231_CFG_REG_ADDR, 0x0000);
        }
        
        calibrate();
        return true;
    }

    // Режим power-down (аналог sleep в INA226)
    void powerDown(bool state) {
        uint16_t cfg = readRegister(INA231_CFG_REG_ADDR) & ~0x0007;
        writeRegister(INA231_CFG_REG_ADDR, cfg | (state ? 0x0000 : 0x0007));
    }

    // Остальные методы аналогичны INA226 (с поправкой на регистры INA231)
    void setAveraging(uint8_t avg) {
        uint16_t cfg = readRegister(INA231_CFG_REG_ADDR) & ~(0b111 << 9);
        writeRegister(INA231_CFG_REG_ADDR, cfg | (avg << 9));
    }

    void setSampleTime(bool ch, uint8_t mode) {
        uint16_t cfg = readRegister(INA231_CFG_REG_ADDR);
        cfg &= ~(0b111 << (ch ? 6 : 3));
        writeRegister(INA231_CFG_REG_ADDR, cfg | (mode << (ch ? 6 : 3)));
    }

    float getShuntVoltage() {
        int16_t val = readRegister(INA231_SHUNT_REG_ADDR);
        return val * 0.0000025f;  // 2.5uV/LSB
    }

    float getVoltage() {
        uint16_t val = readRegister(INA231_VBUS_REG_ADDR);
        return val * 0.00125f;    // 1.25mV/LSB (макс. 28V)
    }

    float getCurrent() {
        int16_t val = readRegister(INA231_CUR_REG_ADDR);
        return val * _current_lsb;
    }

    float getPower() {
        uint16_t val = readRegister(INA231_POWER_REG_ADDR);
        return val * _power_lsb;
    }

    uint16_t getCalibration() {
        _cal_value = readRegister(INA231_CAL_REG_ADDR);
        return _cal_value;
    }

    void setCalibration(uint16_t cal) {
        writeRegister(INA231_CAL_REG_ADDR, cal);
        _cal_value = cal;
    }

    void adjCalibration(int16_t adj) {
        setCalibration(getCalibration() + adj);
    }

private:
    const float _r_shunt;
    const float _i_max;
    const uint8_t _iic_address;
    const uint8_t _variant;

    float _current_lsb = 0;
    float _power_lsb = 0;
    uint16_t _cal_value = 0;

    void writeRegister(uint8_t addr, uint16_t data) {
        Wire.beginTransmission(_iic_address);
        Wire.write(addr);
        Wire.write(highByte(data));
        Wire.write(lowByte(data));
        Wire.endTransmission();
    }

    uint16_t readRegister(uint8_t addr) {
        Wire.beginTransmission(_iic_address);
        Wire.write(addr);
        Wire.endTransmission();
        Wire.requestFrom(_iic_address, (uint8_t)2);
        return Wire.read() << 8 | Wire.read();
    }

    bool testConnection() {
        Wire.beginTransmission(_iic_address);
        return (Wire.endTransmission() == 0);
    }

    void calibrate() {
        _current_lsb = _i_max / 32768.0f;
        _power_lsb = _current_lsb * 25.0f;
        _cal_value = trunc(0.00512f / (_current_lsb * _r_shunt));
        
        // Базовая конфигурация (continuous mode, 1100us для обоих каналов)
        uint16_t cfg = 0x4000 | (INA231_CONV_1100US << 6) | (INA231_CONV_1100US << 3) | 0x0007;
        writeRegister(INA231_CFG_REG_ADDR, cfg);
        setCalibration(_cal_value);
    }
};
#endif