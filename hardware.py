"""Explicit board profiles. Never infer PCB revision from the ESP32 chip ID."""

class Board:
    def __init__(self, config):
        name = getattr(config, 'BOARD', 'V4.3').upper()
        if name not in ('V3', 'V3.1', 'V3.2', 'V4.3'):
            raise ValueError('BOARD must be V3, V3.1, V3.2 or V4.3')
        self.name = name
        self.fem = name == 'V4.3'
        self.gps_enabled = getattr(config, 'GPS_ENABLED', self.fem)
        self.gps_rx = getattr(config, 'GPS_RX_PIN', 39 if self.fem else 4)
        self.gps_tx = getattr(config, 'GPS_TX_PIN', 38 if self.fem else 5)
        self.pps_pin = getattr(config, 'GPS_PPS_PIN', 41 if self.fem else None)
        self.gps_constellations = getattr(config, 'GPS_CONSTELLATIONS', 7 if self.fem else None)
        # Original V3/V3.1 uses active-low ADC divider control. V3.2 uses active-high.
        self.adc_active = getattr(config, 'BATTERY_ADC_ACTIVE', 1 if name in ('V3.2','V4.3') else 0)
        if self.adc_active not in (0,1):
            raise ValueError('BATTERY_ADC_ACTIVE must be 0 or 1')
        self.adc_divider = getattr(config, 'BATTERY_DIVIDER', 4.9 * 1.045)
        # Protect shared pins and UART0 on V3. External GPS pins must be explicitly usable.
        if self.gps_enabled:
            pins = [self.gps_rx,self.gps_tx]
            if self.pps_pin is not None:
                pins.append(self.pps_pin)
            if self.fem:
                if (self.gps_rx,self.gps_tx) != (39,38) or self.pps_pin not in (None,41):
                    raise ValueError('V4.3 GNSS must use RX39 TX38 PPS41 (or no PPS)')
            else:
                safe = (2,4,5,6,7,39,40,41,42,47,48)
                if any(p not in safe for p in pins) or len(set(pins)) != len(pins):
                    raise ValueError('External V3 GNSS pins conflict or are not supported')

    def disable_fem(self, Pin):
        if self.fem:
            for gpio in (5,2,7):
                Pin(gpio, Pin.OUT, value=0)
