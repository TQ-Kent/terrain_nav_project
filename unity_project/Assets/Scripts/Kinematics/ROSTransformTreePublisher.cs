using System;
using System.Collections.Generic;
using System.Linq;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Std;
using RosMessageTypes.Tf2;
using Unity.Robotics.Core;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using TerrainNavigation.Core;
using UnityEngine;

namespace TerrainNavigation.Kinematics
{
    /// <summary>
    /// Publishes the robot's transform tree to /tf for ROS 2 Jazzy.
    /// Broadcasts odom -> base_footprint -> base_link -> ... link frames.
    /// Ported from original ROSTransformTreePublisher with namespace updates.
    /// </summary>
    public class ROSTransformTreePublisher : MonoBehaviour
    {
        const string k_TfTopic = "/tf";

        [SerializeField]
        double m_PublishRateHz = 20f;
        [SerializeField]
        List<string> m_GlobalFrameIds = new List<string> { "odom" };
        // Leave "map" out when slam_toolbox owns the map->odom transform (2D SLAM mode).
        // Use { "map", "odom" } for ground-truth localization (3D pipeline).
        [SerializeField]
        GameObject m_RootGameObject;

        double m_LastPublishTimeSeconds;
        TransformTreeNode m_TransformRoot;
        ROSConnection m_ROS;
        string m_OdomTopic;
        ArticulationBody m_RootBody;

        double PublishPeriodSeconds => 1.0f / m_PublishRateHz;
        bool ShouldPublishMessage => Clock.NowTimeInSeconds > m_LastPublishTimeSeconds + PublishPeriodSeconds;

        void Start()
        {
            if (m_RootGameObject == null)
            {
                Debug.LogWarning($"No GameObject defined as {nameof(m_RootGameObject)}, using {name} as root.");
                m_RootGameObject = gameObject;
            }

            m_ROS = ROSConnection.GetOrCreateInstance();
            m_TransformRoot = new TransformTreeNode(m_RootGameObject);
            m_ROS.RegisterPublisher<TFMessageMsg>(k_TfTopic);
            m_LastPublishTimeSeconds = Clock.time + PublishPeriodSeconds;

            m_OdomTopic = RobotNamespace.Topic(this, "/odom");
            m_ROS.RegisterPublisher<OdometryMsg>(m_OdomTopic);
            foreach (var body in m_RootGameObject.GetComponentsInChildren<ArticulationBody>())
                if (body.isRoot) { m_RootBody = body; break; }
        }

        // Nav2's controllers read the current speed from here; without it they assume the robot is standing still.
        void PublishOdometry()
        {
            if (m_RootBody == null) return;
            var root = m_TransformRoot.Transform;
            var pose = root.To<FLU>();
            var v = root.InverseTransformDirection(m_RootBody.linearVelocity);
            var w = root.InverseTransformDirection(m_RootBody.angularVelocity);
            var odom = new OdometryMsg();
            odom.header = new HeaderMsg(new TimeStamp(Clock.time), "odom");
            odom.child_frame_id = RobotNamespace.Frame(this, m_TransformRoot.name);
            odom.pose.pose.position = new PointMsg(pose.translation.x, pose.translation.y, pose.translation.z);
            odom.pose.pose.orientation = pose.rotation;
            // Unity (x right, y up, z forward, left-handed) -> ROS body frame
            odom.twist.twist.linear = new Vector3Msg(v.z, -v.x, v.y);
            odom.twist.twist.angular = new Vector3Msg(-w.z, w.x, -w.y);
            m_ROS.Publish(m_OdomTopic, odom);
        }

        static void PopulateTFList(List<TransformStampedMsg> tfList, TransformTreeNode tfNode)
        {
            foreach (var childTf in tfNode.Children)
            {
                tfList.Add(TransformTreeNode.ToTransformStamped(childTf));

                if (!childTf.IsALeafNode)
                {
                    PopulateTFList(tfList, childTf);
                }
            }
        }

        void PublishMessage()
        {
            var tfMessageList = new List<TransformStampedMsg>();

            if (m_GlobalFrameIds.Count > 0)
            {
                var tfRootToGlobal = new TransformStampedMsg(
                    new HeaderMsg(new TimeStamp(Clock.time), m_GlobalFrameIds.Last()),
                    RobotNamespace.Frame(this, m_TransformRoot.name),
                    m_TransformRoot.Transform.To<FLU>());
                tfMessageList.Add(tfRootToGlobal);
            }
            else
            {
                Debug.LogWarning($"No {nameof(m_GlobalFrameIds)} specified, transform tree will be local coordinates only.");
            }

            // Chain global frames: map -> odom (identity transforms between them)
            for (var i = 1; i < m_GlobalFrameIds.Count; ++i)
            {
                var tfGlobalToGlobal = new TransformStampedMsg(
                    new HeaderMsg(new TimeStamp(Clock.time), m_GlobalFrameIds[i - 1]),
                    m_GlobalFrameIds[i],
                    new TransformMsg());
                tfMessageList.Add(tfGlobalToGlobal);
            }

            var firstRobotLink = tfMessageList.Count;
            PopulateTFList(tfMessageList, m_TransformRoot);
            // Link frames are named after the GameObjects; with a namespace each robot gets its own copy.
            if (RobotNamespace.Of(this).Length > 0)
            {
                for (var i = firstRobotLink; i < tfMessageList.Count; ++i)
                {
                    tfMessageList[i].header.frame_id = RobotNamespace.Frame(this, tfMessageList[i].header.frame_id);
                    tfMessageList[i].child_frame_id = RobotNamespace.Frame(this, tfMessageList[i].child_frame_id);
                }
            }

            var tfMessage = new TFMessageMsg(tfMessageList.ToArray());
            m_ROS.Publish(k_TfTopic, tfMessage);
            m_LastPublishTimeSeconds = Clock.FrameStartTimeInSeconds;
        }

        void Update()
        {
            if (ShouldPublishMessage)
            {
                PublishMessage();
                PublishOdometry();
            }
        }
    }
}
