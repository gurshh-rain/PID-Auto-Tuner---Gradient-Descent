class pidController:
    def __init__(self, p , i , d):
        self.p = p
        self.i = i
        self.d = d

        self.lower_bound = 0 
        self.upper_bound = 200 

        self.prev_error = 0.0
        self.integral = 0.0
    
    def getP(self, setpoint, measured, time):
        error = setpoint - measured
        pout = error * self.p

        return pout
    
    def getI(self, setpoint, measured, time):
        error = setpoint - measured
        self.integral += error * time
        if(self.integral > self.upper_bound):
            self.integral = self.upper_bound
        elif(self.integral < self.lower_bound):
            self.integral = self.lower_bound

        iout = self.integral * self.i
        return iout
    
    def getD(self, setpoint, measured, time):
        error = setpoint - measured
        derivative = (error - self.prev_error) / time
        dout = derivative * self.d
        self.prev_error = error

        return dout

    def compute(self, setpoint, measured, time):

        pout = self.getP(setpoint, measured, time)

        iout = self.getI(setpoint, measured, time)

        dout = self.getD(setpoint, measured, time)

        output = pout + iout + dout
        
        if(output > self.upper_bound):
            output = self.upper_bound
        elif(output < self.lower_bound):
            output = self.lower_bound
        
        return output


    