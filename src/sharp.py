class sharp_sensor:
    def __init__(self, ep_robot):
        self.ADC_MAX = 1023
        self.ADC_REFERENCE_V = 3.3
        self.VALID_MIN_CM = 4.0
        self.VALID_MAX_CM = 30.0
        self.REGRESSION_SLOPE = 12.1967
        self.REGRESSION_INTERCEPT = 0.0705
        self.DISTANCE_OFFSET_CM = 0.42
        self.sensor_adaptor = ep_robot.sensor_adaptor

    def get_distance(self, board, port):
        adc_value = self.sensor_adaptor.get_adc(id=board, port=port)
        voltage = self.adc_to_voltage(adc_value)
        distance = self.voltage_to_distance_cm(voltage)
        return distance




  


    def adc_to_voltage(self, adc_value):
        """Convert the Sensor Adapter's 10-bit ADC reading to volts."""
        if not 0 <= adc_value <= self.ADC_MAX:
            raise ValueError("ADC value must be in the range 0..1023")
        return adc_value * self.ADC_REFERENCE_V / self.ADC_MAX


    def voltage_to_distance_cm(self, voltage):
        """Estimate distance with the regression, or None outside 4-30 cm."""
        if voltage <= self.REGRESSION_INTERCEPT:
            return None

        distance_cm = ( self.REGRESSION_SLOPE / (voltage - self.REGRESSION_INTERCEPT) + self.DISTANCE_OFFSET_CM)

        if not self.VALID_MIN_CM <= distance_cm <= self.VALID_MAX_CM:
            return None

        return distance_cm