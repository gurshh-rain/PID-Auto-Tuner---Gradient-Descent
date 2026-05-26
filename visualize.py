import matplotlib.pyplot as plt
import numpy as np
import pid

setpoint = 50
p = 0.1
i = 0.1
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
#simulate system
def simulate(p, i, d, setpoint=50, steps=2000, dt=0.01):
    controller = pid.pidController(p, i, d)
    measured = 0.0
    errors, measurements = [], []
    for _ in range(steps):
        output = controller.compute(setpoint, measured, dt)
        measured += (output - measured) * dt
        measurements.append(measured)
        errors.append(setpoint - measured)
    return errors, measurements

def loss(p, i, d, setpoint=50):
    errors, measurements = simulate(p, i, d, setpoint)
    ise       = sum(e**2 for e in errors) / len(errors)
    overshoot = sum(max(m - setpoint, 0)**2 for m in measurements)
    return ise + 1.25 * overshoot

def gradients(p, i, d, eps=1e-2):
    base = loss(p, i, d)
    return (
        (loss(p + eps, i, d) - base) / eps,
        (loss(p, i + eps, d) - base) / eps,
        (loss(p, i, d + eps) - base) / eps,
    )

lr = 0.0001
loss_history = []

for epoch in range(320):
    current_loss = loss(p, i, d)
    loss_history.append(current_loss)
    
    dp, di, dd = gradients(p, i, d)
    
    p -= lr * dp
    i -= lr * di 
    d -= lr * dd 
    
    # Clamp — negative gains destabilize the system
    p = max(p, 0.0)
    i = max(i, 0.0)
    d = max(d, 0.0)
    
    p = min(p, 20)
    i = min(i, 5)
    d = min(d, 2)
    if epoch % 20 == 0:
        print(f"Epoch {epoch:3d} | Loss: {current_loss:.4f} | P={p:.4f} I={i:.4f} D={d:.4f}")

print(f"\nFinal gains → P={p:.4f}, I={i:.4f}, D={d:.4f}")

pid_final = pid.pidController(p, i, d)
measured  = 0.0
times, measurements, errors = [], [], []
pout, iout, dout = [], [], []

for x in range(steps):
    output = pid_final.compute(setpoint, measured, time)
    a = pid_final.getP(setpoint, measured, time)
    b = pid_final.getI(setpoint, measured, time)
    c = pid_final.getD(setpoint, measured, time)
    measured += (output - measured) * time
    pout.append(a); iout.append(b); dout.append(c)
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