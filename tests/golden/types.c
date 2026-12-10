// Golden data for src/types.lisp and the helpers of src/world-types.lisp.
//
//   (units LU)                     b2SetLengthUnitsPerMeter(LU); the defaults below use it
//   (world-def ...) (body-def ...) (filter ...) (query-filter ...) (material ...)
//   (shape-def ...) (chain-def ...) (joint-base KIND ...) (distance ...) (revolute ...)
//   (wheel ...) (explosion ...)    every field of b2Default*Def, in struct order
//   (body-id I1 W0 GEN STORED)     b2StoreBodyId (also shape, chain, joint ids)
//   (world-id I1 GEN STORED)       b2StoreWorldId
//   (contact-id I1 W0 GEN V0 V1 V2)  b2StoreContactId values
//   (soft HZ ZETA H BIAS MASS IMPULSE)   b2MakeSoft
//   (mix-friction A B F) (mix-restitution A B R)
#include "golden.h"

#include "box2d/box2d.h"
#include "contact.h"
#include "solver.h"

static void gu( uint64_t x ) { printf( " %llu", (unsigned long long)x ); }

static void material( b2SurfaceMaterial m )
{
	gf( m.friction ), gf( m.restitution ), gf( m.rollingResistance ), gf( m.tangentSpeed );
	gu( m.userMaterialId ), gi( m.customColor );
}

static void filter( b2Filter f ) { gu( f.categoryBits ), gu( f.maskBits ), gi( f.groupIndex ); }

static void xf( b2Transform t ) { gf( t.p.x ), gf( t.p.y ), gf( t.q.c ), gf( t.q.s ); }

static void jointBase( const char* kind, b2JointDef b )
{
	printf( "(joint-base %s", kind );
	gb( b.userData != NULL ), gu( b2StoreBodyId( b.bodyIdA ) ), gu( b2StoreBodyId( b.bodyIdB ) );
	xf( b.localFrameA ), xf( b.localFrameB );
	gf( b.forceThreshold ), gf( b.torqueThreshold ), gf( b.constraintHertz ), gf( b.constraintDampingRatio );
	gf( b.drawScale ), gb( b.collideConnected );
	printf( ")\n" );
}

static void defaults( float lu )
{
	b2SetLengthUnitsPerMeter( lu );
	printf( "(units" ), gf( lu ), printf( ")\n" );

	b2WorldDef w = b2DefaultWorldDef();
	printf( "(world-def" );
	gf( w.gravity.x ), gf( w.gravity.y ), gf( w.restitutionThreshold ), gi( w.restitutionIterations );
	gb( w.enableRestitutionPropagation ), gf( w.hitEventThreshold ), gf( w.contactHertz );
	gf( w.contactDampingRatio ), gf( w.contactSpeed ), gf( w.maximumLinearSpeed );
	gb( w.frictionCallback != NULL ), gb( w.restitutionCallback != NULL ), gb( w.enableSleep );
	gb( w.enableContinuous ), gi( w.workerCount ), gb( w.enqueueTask != NULL ), gb( w.finishTask != NULL );
	gb( w.userTaskContext != NULL ), gb( w.userData != NULL );
	gi( w.capacity.staticShapeCount ), gi( w.capacity.dynamicShapeCount ), gi( w.capacity.staticBodyCount );
	gi( w.capacity.dynamicBodyCount ), gi( w.capacity.contactCount ), gi( w.capacity.arenaByteCount );
	gi( w.internalValue );
	printf( ")\n" );

	b2BodyDef b = b2DefaultBodyDef();
	printf( "(body-def" );
	gi( b.type ), gd( b.position.x ), gd( b.position.y ), gf( b.rotation.c ), gf( b.rotation.s );
	gf( b.linearVelocity.x ), gf( b.linearVelocity.y ), gf( b.angularVelocity ), gf( b.linearDamping );
	gf( b.angularDamping ), gf( b.gravityScale ), gf( b.sleepThreshold ), gf( b.safetyFactor );
	gb( b.name != NULL ), gb( b.userData != NULL ), gb( b.fixedRotation ), gb( b.enableSleep ), gb( b.isAwake );
	gb( b.isBullet ), gb( b.isEnabled ), gb( b.allowFastRotation ), gb( b.enableContactRecycling );
	gi( b.internalValue );
	printf( ")\n" );

	printf( "(filter" ), filter( b2DefaultFilter() ), printf( ")\n" );
	b2QueryFilter q = b2DefaultQueryFilter();
	printf( "(query-filter" ), gu( q.categoryBits ), gu( q.maskBits ), printf( ")\n" );
	printf( "(material" ), material( b2DefaultSurfaceMaterial() ), printf( ")\n" );

	b2ShapeDef s = b2DefaultShapeDef();
	printf( "(shape-def" );
	gb( s.userData != NULL ), material( s.material ), gf( s.density ), filter( s.filter );
	gb( s.enableCustomFiltering ), gb( s.isSensor ), gb( s.enableSensorEvents ), gb( s.enableContactEvents );
	gb( s.enableHitEvents ), gb( s.enablePreSolveEvents ), gb( s.invokeContactCreation ), gb( s.updateBodyMass );
	gi( s.internalValue );
	printf( ")\n" );

	b2ChainDef c = b2DefaultChainDef();
	printf( "(chain-def" );
	gb( c.userData != NULL ), gb( c.points != NULL ), gi( c.pointCount );
	gf( c.ghost1.x ), gf( c.ghost1.y ), gf( c.ghost2.x ), gf( c.ghost2.y );
	material( c.materials[0] ), gi( c.materialCount ), filter( c.filter ), gb( c.isLoop );
	gb( c.enableSensorEvents ), gi( c.internalValue );
	printf( ")\n" );

	b2DistanceJointDef d = b2DefaultDistanceJointDef();
	jointBase( "distance", d.base );
	printf( "(distance" );
	gf( d.length ), gb( d.enableSpring ), gf( d.lowerSpringForce ), gf( d.upperSpringForce ), gf( d.hertz );
	gf( d.dampingRatio ), gb( d.enableLimit ), gf( d.minLength ), gf( d.maxLength ), gb( d.enableMotor );
	gf( d.maxMotorForce ), gf( d.motorSpeed ), gi( d.internalValue );
	printf( ")\n" );

	b2FilterJointDef fj = b2DefaultFilterJointDef();
	jointBase( "filter", fj.base );
	printf( "(filter-joint" ), gi( fj.internalValue ), printf( ")\n" );

	b2MotorJointDef mo = b2DefaultMotorJointDef();
	jointBase( "motor", mo.base );
	printf( "(motor" );
	gf( mo.linearVelocity.x ), gf( mo.linearVelocity.y ), gf( mo.maxVelocityForce ), gf( mo.angularVelocity );
	gf( mo.maxVelocityTorque ), gf( mo.linearHertz ), gf( mo.linearDampingRatio ), gf( mo.maxSpringForce );
	gf( mo.angularHertz ), gf( mo.angularDampingRatio ), gf( mo.maxSpringTorque ), gi( mo.internalValue );
	printf( ")\n" );

	b2MoverJointDef mv = b2DefaultMoverJointDef();
	jointBase( "mover", mv.base );
	printf( "(mover" );
	gf( mv.linearVelocity.x ), gf( mv.linearVelocity.y ), gf( mv.maxVelocityForce.x ), gf( mv.maxVelocityForce.y );
	gi( mv.internalValue );
	printf( ")\n" );

	b2PogoJointDef pg = b2DefaultPogoJointDef();
	jointBase( "pogo", pg.base );
	printf( "(pogo" );
	gf( pg.normal.x ), gf( pg.normal.y ), gf( pg.hertz ), gf( pg.dampingRatio ), gf( pg.restLength );
	gf( pg.maxTensionForce ), gf( pg.maxCompressionForce ), gf( pg.impulse ), gf( pg.velocity );
	gi( pg.internalValue );
	printf( ")\n" );

	b2PrismaticJointDef pr = b2DefaultPrismaticJointDef();
	jointBase( "prismatic", pr.base );
	printf( "(prismatic" );
	gb( pr.enableSpring ), gf( pr.hertz ), gf( pr.dampingRatio ), gf( pr.targetTranslation );
	gb( pr.enableLimit ), gf( pr.lowerTranslation ), gf( pr.upperTranslation ), gb( pr.enableMotor );
	gf( pr.maxMotorForce ), gf( pr.motorSpeed ), gi( pr.internalValue );
	printf( ")\n" );

	b2RevoluteJointDef r = b2DefaultRevoluteJointDef();
	jointBase( "revolute", r.base );
	printf( "(revolute" );
	gf( r.targetAngle ), gb( r.enableSpring ), gf( r.hertz ), gf( r.dampingRatio ), gf( r.maxSpringTorque );
	gb( r.enableLimit ), gf( r.lowerAngle ), gf( r.upperAngle ), gb( r.enableMotor ), gf( r.maxMotorTorque );
	gf( r.motorSpeed ), gi( r.internalValue );
	printf( ")\n" );

	b2WeldJointDef we = b2DefaultWeldJointDef();
	jointBase( "weld", we.base );
	printf( "(weld" );
	gf( we.linearHertz ), gf( we.angularHertz ), gf( we.linearDampingRatio ), gf( we.angularDampingRatio );
	gi( we.internalValue );
	printf( ")\n" );

	b2MotionLockJointDef ml = b2DefaultMotionLockJointDef();
	jointBase( "motion-lock", ml.base );
	printf( "(motion-lock" ), gb( ml.lockLinearX ), gb( ml.lockLinearY ), gi( ml.internalValue ), printf( ")\n" );

	b2WheelJointDef wh = b2DefaultWheelJointDef();
	jointBase( "wheel", wh.base );
	printf( "(wheel" );
	gb( wh.enableSpring ), gf( wh.hertz ), gf( wh.dampingRatio ), gb( wh.enableLimit ), gf( wh.lowerTranslation );
	gf( wh.upperTranslation ), gb( wh.enableMotor ), gf( wh.maxMotorTorque ), gf( wh.motorSpeed );
	gi( wh.internalValue );
	printf( ")\n" );

	b2ExplosionDef e = b2DefaultExplosionDef();
	printf( "(explosion" );
	gu( e.maskBits ), gd( e.position.x ), gd( e.position.y ), gf( e.radius ), gf( e.falloff );
	gf( e.impulsePerLength );
	printf( ")\n" );
}

int main( void )
{
	defaults( 1.0f );
	defaults( 2.5f );
	b2SetLengthUnitsPerMeter( 1.0f );

	int32_t indices[] = { 0, 1, 2, 77, 65535, 65536, 1000000, 2147483647, -1, -2147483647 - 1 };
	uint16_t small[] = { 0, 1, 7, 127, 65535 };
	for ( int i = 0; i < 10; ++i )
	{
		for ( int k = 0; k < 5; ++k )
		{
			uint16_t w0 = small[( i + k ) % 5], gen = small[( 2 * i + 3 * k ) % 5];
			b2BodyId b = { indices[i], w0, gen };
			printf( "(body-id" ), gi( b.index1 ), gi( b.world0 ), gi( b.generation ), gu( b2StoreBodyId( b ) );
			printf( ")\n" );
			b2ShapeId s = { indices[i], w0, gen };
			printf( "(shape-id" ), gi( s.index1 ), gi( s.world0 ), gi( s.generation ), gu( b2StoreShapeId( s ) );
			printf( ")\n" );
			b2ChainId c = { indices[i], w0, gen };
			printf( "(chain-id" ), gi( c.index1 ), gi( c.world0 ), gi( c.generation ), gu( b2StoreChainId( c ) );
			printf( ")\n" );
			b2JointId j = { indices[i], w0, gen };
			printf( "(joint-id" ), gi( j.index1 ), gi( j.world0 ), gi( j.generation ), gu( b2StoreJointId( j ) );
			printf( ")\n" );
			b2WorldId w = { (uint16_t)indices[i], gen };
			printf( "(world-id" ), gi( w.index1 ), gi( w.generation ), gi( b2StoreWorldId( w ) ), printf( ")\n" );
		}
	}

	int32_t cIndices[] = { 0, 1, 2, 77, 65536, 1000000, 8388607, 8388608, 33554431 };
	uint32_t gens[] = { 0, 1, 65535, 65536, 4294967295u };
	for ( int i = 0; i < 9; ++i )
	{
		for ( int k = 0; k < 5; ++k )
		{
			b2ContactId id = { cIndices[i], (uint16_t)small[( i + k ) % 4], 0, gens[k] };
			uint32_t v[3];
			b2StoreContactId( id, v );
			printf( "(contact-id" ), gi( id.index1 ), gi( id.world0 ), gi( id.generation );
			gi( v[0] ), gi( v[1] ), gi( v[2] ), printf( ")\n" );
		}
	}

	float hz[] = { 0.0f, 1.0f, 30.0f, 60.0f, 7.25f };
	float zeta[] = { 0.0f, 0.7f, 2.0f, 10.0f };
	float h[] = { 1.0f / 240.0f, 1.0f / 60.0f, 0.001f };
	for ( int i = 0; i < 5; ++i )
		for ( int j = 0; j < 4; ++j )
			for ( int k = 0; k < 3; ++k )
			{
				b2Softness s = b2MakeSoft( hz[i], zeta[j], h[k] );
				printf( "(soft" ), gf( hz[i] ), gf( zeta[j] ), gf( h[k] );
				gf( s.biasRate ), gf( s.massScale ), gf( s.impulseScale ), printf( ")\n" );
			}

	for ( int i = 0; i < 40; ++i )
	{
		float a = gfrand( 0.0f, 2.0f ), b = gfrand( 0.0f, 2.0f );
		printf( "(mix-friction" ), gf( a ), gf( b ), gf( b2MixFriction( a, b ) ), printf( ")\n" );
		printf( "(mix-restitution" ), gf( a ), gf( b ), gf( b2MixRestitution( a, b ) ), printf( ")\n" );
	}
	return 0;
}
