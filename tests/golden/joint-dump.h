// Shared by joint.c and joint-scene.c: print a b2JointSim as JOINTSIM (see joint.c).
#pragma once
#include "joint.h"
#include "golden.h"

static void pv( b2Vec2 v )
{
	gf( v.x );
	gf( v.y );
}

static void pxf( b2Transform t )
{
	gf( t.p.x );
	gf( t.p.y );
	gf( t.q.c );
	gf( t.q.s );
}

static void psoft( b2Softness s )
{
	gf( s.biasRate );
	gf( s.massScale );
	gf( s.impulseScale );
}

static void dumpMember( b2JointSim* s )
{
	switch ( s->type )
	{
		case b2_distanceJoint:
		{
			b2DistanceJoint* j = &s->distanceJoint;
			gf( j->length );
			gf( j->hertz );
			gf( j->dampingRatio );
			gf( j->lowerSpringForce );
			gf( j->upperSpringForce );
			gf( j->minLength );
			gf( j->maxLength );
			gf( j->maxMotorForce );
			gf( j->motorSpeed );
			gf( j->impulse );
			gf( j->lowerImpulse );
			gf( j->upperImpulse );
			gf( j->motorImpulse );
			gi( j->indexA );
			gi( j->indexB );
			pv( j->anchorA );
			pv( j->anchorB );
			pv( j->deltaCenter );
			psoft( j->distanceSoftness );
			gf( j->axialMass );
			gb( j->enableSpring );
			gb( j->enableLimit );
			gb( j->enableMotor );
		}
		break;
		case b2_filterJoint:
			break;
		case b2_motorJoint:
		{
			b2MotorJoint* j = &s->motorJoint;
			pv( j->linearVelocity );
			gf( j->maxVelocityForce );
			gf( j->angularVelocity );
			gf( j->maxVelocityTorque );
			gf( j->linearHertz );
			gf( j->linearDampingRatio );
			gf( j->maxSpringForce );
			gf( j->angularHertz );
			gf( j->angularDampingRatio );
			gf( j->maxSpringTorque );
			pv( j->linearVelocityImpulse );
			gf( j->angularVelocityImpulse );
			pv( j->linearSpringImpulse );
			gf( j->angularSpringImpulse );
			psoft( j->linearSpring );
			psoft( j->angularSpring );
			gi( j->indexA );
			gi( j->indexB );
			pxf( j->frameA );
			pxf( j->frameB );
			pv( j->deltaCenter );
			pv( j->linearMass.cx );
			pv( j->linearMass.cy );
			gf( j->angularMass );
		}
		break;
		case b2_moverJoint:
		{
			b2MoverJoint* j = &s->moverJoint;
			pv( j->linearVelocity );
			pv( j->maxVelocityForce );
			pv( j->linearVelocityImpulse );
			gi( j->indexA );
			gi( j->indexB );
			pxf( j->frameA );
			pxf( j->frameB );
			gf( j->linearMass );
		}
		break;
		case b2_pogoJoint:
		{
			b2PogoJoint* j = &s->pogoJoint;
			pv( j->normal );
			gf( j->restLength );
			gf( j->hertz );
			gf( j->dampingRatio );
			gf( j->maxTensionForce );
			gf( j->maxCompressionForce );
			gf( j->impulse );
			gi( j->indexA );
			gi( j->indexB );
			pxf( j->frameA );
			pxf( j->frameB );
			pv( j->deltaCenter );
			gf( j->linearMass );
			gf( j->velocity );
		}
		break;
		case b2_prismaticJoint:
		{
			b2PrismaticJoint* j = &s->prismaticJoint;
			pv( j->impulse );
			gf( j->springImpulse );
			gf( j->motorImpulse );
			gf( j->lowerImpulse );
			gf( j->upperImpulse );
			gf( j->hertz );
			gf( j->dampingRatio );
			gf( j->targetTranslation );
			gf( j->maxMotorForce );
			gf( j->motorSpeed );
			gf( j->lowerTranslation );
			gf( j->upperTranslation );
			gi( j->indexA );
			gi( j->indexB );
			pxf( j->frameA );
			pxf( j->frameB );
			pv( j->deltaCenter );
			psoft( j->springSoftness );
			gb( j->enableSpring );
			gb( j->enableLimit );
			gb( j->enableMotor );
		}
		break;
		case b2_revoluteJoint:
		{
			b2RevoluteJoint* j = &s->revoluteJoint;
			pv( j->linearImpulse );
			gf( j->springImpulse );
			gf( j->motorImpulse );
			gf( j->lowerImpulse );
			gf( j->upperImpulse );
			gf( j->hertz );
			gf( j->dampingRatio );
			gf( j->maxSpringTorque );
			gf( j->targetAngle );
			gf( j->maxMotorTorque );
			gf( j->motorSpeed );
			gf( j->lowerAngle );
			gf( j->upperAngle );
			gi( j->indexA );
			gi( j->indexB );
			pxf( j->frameA );
			pxf( j->frameB );
			pv( j->deltaCenter );
			gf( j->axialMass );
			psoft( j->springSoftness );
			gb( j->enableSpring );
			gb( j->enableMotor );
			gb( j->enableLimit );
		}
		break;
		case b2_weldJoint:
		{
			b2WeldJoint* j = &s->weldJoint;
			gf( j->linearHertz );
			gf( j->linearDampingRatio );
			gf( j->angularHertz );
			gf( j->angularDampingRatio );
			psoft( j->linearSpring );
			psoft( j->angularSpring );
			pv( j->linearImpulse );
			gf( j->angularImpulse );
			gi( j->indexA );
			gi( j->indexB );
			pxf( j->frameA );
			pxf( j->frameB );
			pv( j->deltaCenter );
			gf( j->axialMass );
		}
		break;
		case b2_wheelJoint:
		{
			b2WheelJoint* j = &s->wheelJoint;
			gf( j->perpImpulse );
			gf( j->motorImpulse );
			gf( j->springImpulse );
			gf( j->lowerImpulse );
			gf( j->upperImpulse );
			gf( j->maxMotorTorque );
			gf( j->motorSpeed );
			gf( j->lowerTranslation );
			gf( j->upperTranslation );
			gf( j->hertz );
			gf( j->dampingRatio );
			gi( j->indexA );
			gi( j->indexB );
			pxf( j->frameA );
			pxf( j->frameB );
			pv( j->deltaCenter );
			gf( j->perpMass );
			gf( j->motorMass );
			gf( j->axialMass );
			psoft( j->springSoftness );
			gb( j->enableSpring );
			gb( j->enableMotor );
			gb( j->enableLimit );
		}
		break;
		case b2_motionLockJoint:
		{
			b2MotionLockJoint* j = &s->motionLockJoint;
			pv( j->linearImpulse );
			gi( j->indexA );
			gi( j->indexB );
			pxf( j->frameA );
			pxf( j->frameB );
			pv( j->separation );
			gb( j->lockLinear[0] );
			gb( j->lockLinear[1] );
			gb( j->diagonal );
		}
		break;
	}
}

static void dumpJointSim( b2JointSim* s )
{
	printf( " (" );
	gi( s->jointId );
	gi( s->bodyIdA );
	gi( s->bodyIdB );
	gi( s->type );
	pxf( s->localFrameA );
	pxf( s->localFrameB );
	gf( s->invMassA );
	gf( s->invMassB );
	gf( s->invIA );
	gf( s->invIB );
	gf( s->constraintHertz );
	gf( s->constraintDampingRatio );
	psoft( s->constraintSoftness );
	gf( s->forceThreshold );
	gf( s->torqueThreshold );
	dumpMember( s );
	printf( ")" );
}

