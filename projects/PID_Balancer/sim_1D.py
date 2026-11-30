import time

P_const = 0.1
I_const = 0
D_const = 0.3

pos = 100

stable = 0 
tilt = 0
velocity = 0

opt = 0
integral = 0
error = opt - pos
last_error = error

while stable < 20:
    error = opt - pos


    # Proportion
    tilt = error * P_const
    # Integral
    integral += error
    tilt += integral * I_const
    #Defrential
    speed =  error - last_error
    last_error = error
    tilt += speed * D_const

    #Friction
    velocity += tilt
    if velocity <= 200:
        velocity *= 0.9
    else:
        velocity = (velocity/abs(velocity))*180
    pos += velocity * 1.314
    
    print(pos)
    
    if abs(pos) <= 0.05:
        stable += 1
    else:
        stable = 0
    time.sleep(0.2)