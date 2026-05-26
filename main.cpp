#include <iostream>
#include <algorithm>


class pidController { 
    private:
        double p, i, d;
        double prev_error;
        double upper_bound = 200;
        double lower_bound = 0;
 
    public:
        pidController(double p, double i, double d){
            this->p = p;
            this->i = i;
            this->d = d;
        }

        double compute(double setpoint, double measuredValue, double time){
            //Proportional
            double error = setpoint - measuredValue;
            double pout = error * p;

            //Integral
            double integral = integral + ((error-prev_error) * time);
            if(integral > upper_bound){
                integral = upper_bound;
            }
            else if(integral < lower_bound){
                integral = lower_bound;
            }
            double iout = integral * i;

            //Derivative
            double derivative = (error-prev_error) / time;
            double dout = derivative * d;

            double output = pout + iout + dout;

            
            prev_error = error;
            return output;

        }

};
int main(){
    double setpoint = 60;

    double proportional = 0;
    double integral = 0;
    double derivative = 0;
    
    pidController pid(proportional, integral, derivative);

    double measuredValue = 0;

    double iterationTime = 0.1; //10ms

    double steps = 1000; // 10sec

    for(int i = 0; i < steps; i++){
        double output = pid.compute(setpoint, measuredValue, iterationTime);

        measuredValue += (output - measuredValue) / iterationTime;

        std::cout << "Measured: " << measuredValue << "Setpoint: " << setpoint;

    }
    

}
