import matplotlib.pyplot as plt
import numpy as np
import pid

setpoint = 50.0
p = 0
i = 0
d = 0.01
time = 0.01
steps = 2000
#brute-force method
#settling_time = time * steps
#prev_time = time * steps

#for i_val in np.arange(0, 2, 0.1):
#    value = 0
#    for p_val in np.arange(0, 3, 0.1):
#        pid_tune = pid.pidController(p_val, i_val, d)
#        for test in range(steps):
#            output = pid_tune.compute(setpoint, value, time)
#
#            value += (output - value) * time
#
#            if(setpoint - 2 <= value < setpoint + 1):
#                use_val = True
#                for h in range(600):
#                    value += (output - value) * time
#                    if value > setpoint: use_val = False
#               if use_val:
#                    settling_time = time * test
#                    break
#        if(settling_time < prev_time):
#            prev_time = settling_time
#            p = p_val
#            i = i_val

#gradient descent:
pid1 = pid.pidController(p, i ,d)
measured = 0



print('P:', p, '\nI:', i, '\nD:', d)

measured = 0


times, measurements, errors = [], [], []
pout, iout, dout = [], [], []
for x in range(steps):
    output = pid1.compute(setpoint, measured, time)
    a = pid1.getP(setpoint, measured, time)
    b = pid1.getI(setpoint, measured, time)
    c = pid1.getD(setpoint, measured, time)
    measured += (output - measured) * time

    pout.append(a)
    iout.append(b)
    dout.append(c)
    times.append(x * time)
    measurements.append(measured)
    errors.append(setpoint - measured)



plt.subplot(2,3,1)
plt.axhline(setpoint, linestyle='dashed', color = 'r')

plt.plot(times, measurements)

plt.xlabel('time')
plt.ylabel('measurements')
plt.title("measurements vs setpoint")

plt.subplot(2,3,2)
plt.plot(times, errors)
plt.xlabel('time')
plt.ylabel('errors')
plt.title('errors over time')


plt.subplot(2,3,3) 
plt.plot(times, pout, label='P')
plt.plot(times, iout, label='I')
plt.plot(times, dout, label='D')
plt.legend()
plt.xlabel('time')
plt.ylabel('P/I/D')
plt.title('P/I/D vs time')


plt.show()