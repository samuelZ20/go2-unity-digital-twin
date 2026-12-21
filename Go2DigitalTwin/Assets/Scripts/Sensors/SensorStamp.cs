// Carimbo de tempo dos sensores: relógio de parede (UTC, época Unix), o mesmo que os nós ROS 2
// usam sem use_sim_time (o simulador MuJoCo publica com o relógio do sistema).

using System;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Std;

public static class SensorStamp
{
    public static TimeMsg Now()
    {
        long ticks = DateTime.UtcNow.Ticks - DateTime.UnixEpoch.Ticks; // 1 tick = 100 ns
        long sec = ticks / TimeSpan.TicksPerSecond;
        uint nsec = (uint)((ticks % TimeSpan.TicksPerSecond) * 100);
#if ROS2
        return new TimeMsg((int)sec, nsec);
#else
        return new TimeMsg((uint)sec, nsec);
#endif
    }

    public static HeaderMsg Header(string frameId)
    {
#if ROS2
        return new HeaderMsg(Now(), frameId);
#else
        return new HeaderMsg(0, Now(), frameId);
#endif
    }
}
