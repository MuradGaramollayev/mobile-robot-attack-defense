# Walkthrough

Plain-English notes for explaining this project in an interview.

## One-minute version

A robot trusts two things: its sensors and its commands. I attack both in a simulation. For commands, a signature and a counter solve the problem. For sensors there is no key, so I compare each reading with what the filter expects and drop the ones that do not fit. When too much is dropped, the robot stops. I also show a case where this method makes things worse.

## Follow the code

1. `robot.py`: the true robot, the path and the simple steering rule.
2. `ekf.py`: the filter. `predict` moves the estimate, `_update` corrects it and contains the gate.
3. `link.py`: command frames and their checks.
4. `simulation.py`: one loop with all parts. The attack is a few lines inside the loop, so it is easy to see what the attacker can do.

## The gate in simple words

The filter predicts what a sensor should say and how uncertain this prediction is. The difference is the innovation `y`. Its covariance is `S`. The value `y' S^-1 y` follows a chi-square distribution when everything is normal. If it is above the 99.9 % limit, the reading is very unlikely and is ignored.

## Questions to expect

**Why is the speed part of the state?** Then odometry and gyro are measurements that can be checked. If odometry drove the prediction directly, there would be nothing to compare it with.

**Why check the tag before the rate limit?** If forged frames used up the budget, an attacker could block the operator by flooding. Only authentic frames count.

**Why does the sensor stop need a manual restart?** When odometry and gyro disagree with the model at the same time, the robot cannot know which source is right.

**Why is a 0.10 m/s bias worse than 0.30 m/s?** The large one is always rejected. The moderate one is accepted sometimes. Each accepted reading shifts the estimate, and then good beacon readings look wrong.

**How would you improve it?** CUSUM on the innovations to catch small, constant biases. Or adding the bias to the filter state.
