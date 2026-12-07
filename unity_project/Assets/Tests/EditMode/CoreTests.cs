using NUnit.Framework;
using RosMessageTypes.BuiltinInterfaces;
using TerrainNavigation.Core;
using Unity.Robotics.Core;
using UnityEngine;

public class CoreTests
{
    [Test]
    public void TimeStampSplitsSecondsAndNanoseconds()
    {
        TimeMsg msg = new TimeStamp(12.25);
        Assert.AreEqual(12, msg.sec);
        Assert.AreEqual(250000000u, msg.nanosec);
    }

    [Test]
    public void RosTransformUsesForwardLeftUp()
    {
        var go = new GameObject("t");
        go.transform.localPosition = new Vector3(1, 2, 3); // Unity: right, up, forward
        var t = go.transform.ToROSTransform().translation;
        Object.DestroyImmediate(go);
        Assert.AreEqual(3, t.x, 1e-6);
        Assert.AreEqual(-1, t.y, 1e-6);
        Assert.AreEqual(2, t.z, 1e-6);
    }

    [Test]
    public void RobotNamespacePrefixesTopicsAndFrames()
    {
        var go = new GameObject("r");
        var ns = go.AddComponent<RobotNamespace>();
        Assert.AreEqual("/scan", RobotNamespace.Topic(ns, "/scan"));
        ns.robotNamespace = "/robot1/";
        Assert.AreEqual("/robot1/scan", RobotNamespace.Topic(ns, "/scan"));
        Assert.AreEqual("robot1/cmd_vel", RobotNamespace.Topic(ns, "cmd_vel"));
        Assert.AreEqual("robot1/base_link", RobotNamespace.Frame(ns, "base_link"));
        Object.DestroyImmediate(go);
    }
}
