using UnityEngine;

namespace Unity.Robotics.Core
{
    /// <summary>
    /// Simulation time in seconds, for ROS time stamps.
    /// Ported from Robotics-Nav2-SLAM-Example for Unity 6 + ROS 2 Jazzy.
    /// </summary>
    public static class Clock
    {
        /// <summary>Time at the start of the current frame.</summary>
        public static double time => Time.timeAsDouble;

        /// <summary>Time right now, including what has passed since the frame started.</summary>
        public static double Now =>
            Time.timeAsDouble + (Time.realtimeSinceStartupAsDouble - Time.unscaledTimeAsDouble) * Time.timeScale;
    }
}
