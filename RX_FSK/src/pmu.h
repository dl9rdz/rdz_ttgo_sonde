#include <inttypes.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#define AXP192_SLAVE_ADDRESS 0x34

enum { TYPE_NONE=-1, TYPE_UNKNOWN=0, TYPE_AXP192, TYPE_AXP2101 };


/* Simple function to get battery voltage on systems that do not have a PMU */
float getBattNoPMU();

class PMU {
protected:
    PMU(i2c_master_dev_handle_t dev) : _dev(dev) { };

    // I2C device handle for the PMU (on the bus created by Arduino's Wire.begin())
    i2c_master_dev_handle_t _dev;
    // Recursive mutex: serializes register access and keeps read-modify-write
    // and multi-register reads atomic across tasks
    static SemaphoreHandle_t _lock;
    friend class PMULock;

public:
    virtual ~PMU();

    // Requires that the I2C bus on port 0 has already been created by Wire.begin()
    static PMU *getInstance();
    int type;

    static int readRegisterDev(i2c_master_dev_handle_t dev, uint8_t reg);
    int readRegister(uint8_t reg);
    uint16_t readRegisters_8_4(uint8_t reghi, uint8_t reglo);
    uint16_t readRegisters_8_5(uint8_t reghi, uint8_t reglo);
    int writeRegister(uint8_t reg, uint8_t val);
    int getRegisterBit(uint8_t reg, uint8_t bit);
    int setRegisterBit(uint8_t reg, uint8_t bit);
    int clearRegisterBit(uint8_t reg, uint8_t bit);

    int handleIRQ();

    virtual int init() = 0;
    virtual void disableAllIRQ() = 0;
    virtual void enableIRQ() = 0;
    virtual int getIrqKeyStatus() = 0;

    virtual int isBatteryConnected() = 0;
    virtual int isVbusIn() = 0;
    virtual int isCharging() = 0;
    virtual float getBattVoltage() = 0;
    virtual float getBattDischargeCurrent() = 0;
    virtual float getBattChargeCurrent() = 0;
    virtual float getAcinVoltage() = 0;
    virtual float getAcinCurrent() = 0;
    virtual float getVbusVoltage() = 0;
    virtual float getVbusCurrent() = 0;
    virtual float getTemperature() = 0;

};

/* Interface */
class AXP192PMU : public PMU {
public:
    AXP192PMU(i2c_master_dev_handle_t dev) : PMU(dev) { type = TYPE_AXP192; };
    int init();
    void disableAllIRQ();
    void enableIRQ();
    int getIrqKeyStatus();

    int isBatteryConnected();
    int isVbusIn();
    int isCharging();
    float getBattVoltage();
    float getBattDischargeCurrent();
    float getBattChargeCurrent();
    float getAcinVoltage();
    float getAcinCurrent();
    float getVbusVoltage();
    float getVbusCurrent();
    float getTemperature();

protected:
    void _enableIRQ(uint8_t addr, uint8_t mask);

    int setVoltageReg(uint8_t reg, uint8_t regval);
    int setDC1(uint16_t millivolt);
    int setDC2(uint16_t millivolt);
    int setDC3(uint16_t millivolt);
    int setLDO2(uint16_t millivolt);
    int setLDOio(uint16_t millivolt);

    int enableDC1(bool onff = true);
    int enableDC3(bool onoff = true);
    int enableLDO2(bool onoff = true);
    int enableLDO3(bool onoff = true);
    int enableDC2(bool onoff = true);
    int enableEXTEN(bool onoff = true);

    int enableADC(uint8_t channels);
}; 

class AXP2101PMU : public PMU {
public:
    AXP2101PMU(i2c_master_dev_handle_t dev) : PMU(dev) { type = TYPE_AXP2101; };
    int init();
    void disableAllIRQ();
    void enableIRQ();
    int getIrqKeyStatus();

    int isBatteryConnected();
    int isVbusIn();
    int isCharging();
    float getBattVoltage();
    float getBattDischargeCurrent();
    float getBattChargeCurrent();
    float getAcinVoltage();
    float getAcinCurrent();
    float getVbusVoltage();
    float getVbusCurrent();
    float getTemperature();

protected:
    void _enableIRQ(uint8_t addr, uint8_t mask);

    int setVBACKUP(uint16_t millivolt);
    int setDCDC1(uint16_t millivolt);
    int setALDO2(uint16_t millivolt);
    int setALDO3(uint16_t millivolt);

};
