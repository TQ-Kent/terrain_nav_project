Written for: your team and lecturer, spoken aloud by you in about two minutes.

---

**1. RPP: one path**

"In normal driving, our robot uses RPP, Regulated Pure Pursuit. It picks a point about 40 centimetres ahead on the planned route and steers towards it, like a driver watching the road just in front of the car. It slows down in curves and near obstacles.

RPP is simple and fast, but it only considers **one path**. If an obstacle is too close to that path, its speed drops to zero. It has no plan B, so if nothing changes, it stays stopped."

**2. MPPI: many paths**

"MPPI, Model Predictive Path Integral, considers **many paths**. It works in four steps:

1. **Try:** it creates 140 random sequences of speed and turning commands.
2. **Predict:** it simulates each one 2.2 seconds ahead, including where the moving obstacles will be.
3. **Score:** a path gets a huge penalty for coming too close to an obstacle, and a better score for ending near the route.
4. **Combine:** it averages all the paths, and the best ones count the most. The robot uses only the first command, then repeats everything 10 times per second."

**3. Why MPPI gets the robot unstuck**

"When RPP stops, the robot needs a different way out. MPPI can find one because it also tries turning, going around, or even reversing slowly. So when RPP stalls twice in a row, MPPI takes over for 2.5 seconds, then the robot returns to normal driving.

We don't use MPPI all the time because RPP is simpler and steadier on a clear route, while MPPI needs more computation and its random tries can make the motion less smooth."

**4. Closing line**

"In short: **RPP follows the route. MPPI searches for a way out when the route is blocked.**"

---

**For one slide**

| | RPP | MPPI |
|---|---|---|
| Paths checked | 1 | 140 |
| Looks ahead | 0.85 s | 2.2 s |
| Predicts moving obstacles | No | Yes |
| Reverses | No | Yes, slowly |
| Used for | Normal driving | Getting unstuck |

**If someone asks "Does it always work?"** "No. If the robot is already too close to a wall, Nav2's safety monitor blocks every command, including MPPI's. MPPI was also active only about 1% of the time in our tests, so it is a backup, not the main driver."

I haven't measured the smoothness and computation comparison in section 3 on our robot; it follows from how the two methods work. The script isn't saved to a file. The Unity comparison is almost done, at 28 of 30 trips.