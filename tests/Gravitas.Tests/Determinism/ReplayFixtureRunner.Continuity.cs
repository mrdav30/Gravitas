using System;
using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

/// <content>Creates symmetric support ties and coupled chains in the native replay fixtures.</content>
internal sealed partial class ReplayFixtureRunner
{
    private readonly List<Func<long>> _chainImpulses = new();

    private void LinkChain(ReplayActor actor, int other)
    {
        if (actor.Dimension == "2D")
        {
            var joint = Context.Constraints2D.RegisterJoint(new JointDefinition2D(
                _bodies2D[actor.Id], _bodies2D[other],
                new JointFrame2D(Vector2d.Right, Fixed64.Zero),
                new JointFrame2D(-Vector2d.Right, Fixed64.Zero),
                JointType2D.Pin, JointLimit2D.Unrestricted, JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
            _chainImpulses.Add(() => joint.LastSolveMetrics.IncrementalImpulseMagnitude.m_rawValue);
        }
        else
        {
            var joint = Context.Constraints3D.RegisterJoint(new JointDefinition3D(
                _bodies3D[actor.Id], _bodies3D[other],
                new FixedTransform(Vector3d.Right, FixedQuaternion.Identity, Vector3d.One),
                new FixedTransform(-Vector3d.Right, FixedQuaternion.Identity, Vector3d.One),
                JointType3D.BallSocket, JointLimit3D.Unrestricted, JointMotor3D.Disabled, JointCollisionPolicy.SuppressLinked));
            _chainImpulses.Add(() => joint.LastSolveMetrics.IncrementalImpulseMagnitude.m_rawValue);
        }
    }

    private void AddSupportPair(ReplayActor actor)
    {
        // Retire the temporary slot between the left and right registrations.
        // The right support gets the lower ID even though it registered last.
        if (actor.Dimension == "3D")
        {
            var body = _bodies3D[actor.Id];
            body.UseAutomaticGrounding(checkGroundImmediately: false);
            body.GroundProbeMode = GroundProbeMode.Ray;
            body.GroundedDistanceRay = body.GroundDownDistanceOnAir = (Fixed64)3;
            body.OnGrounded += grounded => _events.Add($"ground:{actor.Id}:{grounded}");
            var temporary = Sphere((Fixed64)8);
            var left = Sphere(-Fixed64.Half);
            temporary.Deactivate();
            var right = Sphere(Fixed64.Half);
            Assert.True(right.Id < left.Id);
            body.CheckGround();
            Assert.Same(left.Transform, body.HitPlatform);
        }
        else
        {
            var body = _bodies2D[actor.Id];
            body.GroundProbeMode = GroundProbeMode2D.SweptCircle;
            body.GroundProbeRadius = Fixed64.Half;
            body.GroundedDistanceRay = body.GroundDownDistanceOnAir = (Fixed64)3;
            body.OnGrounded += grounded => _events.Add($"ground:{actor.Id}:{grounded}");
            var temporary = Circle((Fixed64)8);
            var left = Circle(-Fixed64.Half);
            temporary.Deactivate();
            var right = Circle(Fixed64.Half);
            Assert.True(right.Id < left.Id);
        }
        ReusedSlots++;

        LSSphereCollider Sphere(Fixed64 x)
        {
            var collider = new LSSphereCollider { Radius = Fixed64.One };
            _scenario.InitializeStaticCollider(collider, Vector3d.Right * x);
            _hostIds.Add(collider, actor.Id + (x < Fixed64.Zero ? 1 : 2));
            return collider;
        }

        LSCircleCollider2D Circle(Fixed64 x)
        {
            var collider = new LSCircleCollider2D(Fixed64.One);
            collider.InitializeWithNoBody(new TestMatterAgent(Context,
                new FixedTransform(Vector3d.Right * x, FixedQuaternion.Identity, Vector3d.One)));
            _hostIds.Add(collider, actor.Id + (x < Fixed64.Zero ? 1 : 2));
            return collider;
        }
    }
}
