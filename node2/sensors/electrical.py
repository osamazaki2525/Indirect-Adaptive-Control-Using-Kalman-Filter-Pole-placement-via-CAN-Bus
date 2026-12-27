"""INA219 and ADS1115 register acquisition; protected differential voltage only.
Supply current is not independent armature current. Stationary checks do not
qualify PWM transients. Register settings unchanged from v1.9.1.
"""
import time
from config.home import INA_ADDRESS, ADS_ADDRESS, I2C_BUS
INA_CONFIG = 0x3DDF  # 32 V range, +/-320 mV, 8 averages each, continuous
ADS_FSR = 4.096
ADS_BASE_CONFIG = 0x0283  # differential A0-A1, +/-4.096 V, continuous, 128 SPS
R_TOP, R_GND, R_BIAS = 33000.0, 6800.0, 15000.0
SUPPLY_SCALE = (R_TOP + R_GND) / R_GND
MOTOR_SCALE = 1 + R_TOP/R_GND + R_TOP/R_BIAS


def signed16(value):
    return value - 65536 if value & 0x8000 else value


def read16(bus, addr, reg):
    hi, lo = bus.read_i2c_block_data(addr, reg, 2)
    return (hi << 8) | lo


def write16(bus, addr, reg, value):
    bus.write_i2c_block_data(addr, reg, [value >> 8, value & 255])


class Electrical:
    def __init__(self, bus, mode, r_shunt, scale, offset):
        self.bus, self.mode, self.r_shunt = bus, mode, r_shunt
        self.scale, self.offset = scale, offset
        ads_config = ADS_BASE_CONFIG | (0x4000 if mode == 'supply' else 0)
        write16(bus, INA_ADDRESS, 0, INA_CONFIG)
        write16(bus, ADS_ADDRESS, 1, ads_config)
        time.sleep(0.06)
        if read16(bus, INA_ADDRESS, 0) != INA_CONFIG:
            raise RuntimeError('INA219 config readback failed')
        if read16(bus, ADS_ADDRESS, 1) & 0x7FFF != ads_config:
            raise RuntimeError('ADS1115 config readback failed')

    def read(self):
        shunt = signed16(read16(self.bus, INA_ADDRESS, 1)) * 1e-5
        bus_raw = read16(self.bus, INA_ADDRESS, 2)
        supply = (bus_raw >> 3) * .004
        current = shunt / self.r_shunt
        adc_raw = signed16(read16(self.bus, ADS_ADDRESS, 0))
        adc_v = adc_raw * ADS_FSR / 32768
        measured_v = (adc_v - self.offset)*self.scale
        if abs(shunt) >= .319 or abs(adc_raw) >= 32760:
            raise RuntimeError('ADC or shunt saturated; inspect wiring/range')
        return supply, current, shunt, adc_raw, adc_v, measured_v, bus_raw & 1


