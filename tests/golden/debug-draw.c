// Debug drawing golden: scenes built through the public API, stepped, and
// drawn with b2World_Draw under a set of b2DebugDraw configurations. Every
// callback invocation prints one form; floats are printed as their bit
// patterns (u32 for float, u64 for double), colors as integers.
//
//   (:draw SCENE STEP CONFIG CALL ...)
//
//   (:polygon PX PY C S (X0 Y0 ...) COUNT COLOR)
//   (:solid-polygon PX PY C S (X0 Y0 ...) COUNT RADIUS COLOR)
//   (:circle X Y RADIUS COLOR)
//   (:solid-circle PX PY C S CX CY RADIUS COLOR)
//   (:capsule X1 Y1 X2 Y2 RADIUS COLOR)
//   (:line X1 Y1 X2 Y2 COLOR)
//   (:transform PX PY C S)
//   (:point X Y SIZE COLOR)
//   (:string X Y "TEXT" COLOR)
//   (:bounds LX LY UX UY COLOR)
//
// The scenes and configurations are mirrored line by line in
// tests/debug-draw.lisp; change both together. Bodies are created in
// statement order (never two creations in one argument list: C leaves their
// order unspecified).
#include "golden.h"

#include "box2d/box2d.h"
#include "box2d/math_functions.h"

#include <string.h>

// ------------------------------------------------------------------ callbacks

static void pf( float x )
{
	uint32_t b;
	memcpy( &b, &x, 4 );
	printf( " %u", b );
}

static void pd( double x )
{
	uint64_t b;
	memcpy( &b, &x, 8 );
	printf( " %llu", (unsigned long long)b );
}

static void pc( b2HexColor c )
{
	printf( " %u", (unsigned)c );
}

static void pxf( b2WorldTransform t )
{
	pd( t.p.x );
	pd( t.p.y );
	pf( t.q.c );
	pf( t.q.s );
}

static void pverts( const b2Vec2* v, int n )
{
	printf( " (" );
	for ( int i = 0; i < n; ++i )
	{
		pf( v[i].x );
		pf( v[i].y );
	}
	printf( ")" );
}

static void DrawPolygon( b2WorldTransform t, const b2Vec2* v, int n, b2HexColor c, void* ctx )
{
	(void)ctx;
	printf( "\n (:polygon" );
	pxf( t );
	pverts( v, n );
	gi( n );
	pc( c );
	printf( ")" );
}

static void DrawSolidPolygon( b2WorldTransform t, const b2Vec2* v, int n, float r, b2HexColor c, void* ctx )
{
	(void)ctx;
	printf( "\n (:solid-polygon" );
	pxf( t );
	pverts( v, n );
	gi( n );
	pf( r );
	pc( c );
	printf( ")" );
}

static void DrawCircle( b2Pos p, float r, b2HexColor c, void* ctx )
{
	(void)ctx;
	printf( "\n (:circle" );
	pd( p.x );
	pd( p.y );
	pf( r );
	pc( c );
	printf( ")" );
}

static void DrawSolidCircle( b2WorldTransform t, b2Vec2 center, float r, b2HexColor c, void* ctx )
{
	(void)ctx;
	printf( "\n (:solid-circle" );
	pxf( t );
	pf( center.x );
	pf( center.y );
	pf( r );
	pc( c );
	printf( ")" );
}

static void DrawSolidCapsule( b2Pos p1, b2Pos p2, float r, b2HexColor c, void* ctx )
{
	(void)ctx;
	printf( "\n (:capsule" );
	pd( p1.x );
	pd( p1.y );
	pd( p2.x );
	pd( p2.y );
	pf( r );
	pc( c );
	printf( ")" );
}

static void DrawLine( b2Pos p1, b2Pos p2, b2HexColor c, void* ctx )
{
	(void)ctx;
	printf( "\n (:line" );
	pd( p1.x );
	pd( p1.y );
	pd( p2.x );
	pd( p2.y );
	pc( c );
	printf( ")" );
}

static void DrawTransform( b2WorldTransform t, void* ctx )
{
	(void)ctx;
	printf( "\n (:transform" );
	pxf( t );
	printf( ")" );
}

static void DrawPoint( b2Pos p, float size, b2HexColor c, void* ctx )
{
	(void)ctx;
	printf( "\n (:point" );
	pd( p.x );
	pd( p.y );
	pf( size );
	pc( c );
	printf( ")" );
}

static void DrawString( b2Pos p, const char* s, b2HexColor c, void* ctx )
{
	(void)ctx;
	printf( "\n (:string" );
	pd( p.x );
	pd( p.y );
	printf( " \"" );
	for ( ; *s; ++s )
	{
		if ( *s == '"' || *s == '\\' )
			putchar( '\\' );
		putchar( *s );
	}
	printf( "\"" );
	pc( c );
	printf( ")" );
}

static void DrawBounds( b2AABB a, b2HexColor c, void* ctx )
{
	(void)ctx;
	printf( "\n (:bounds" );
	pf( a.lowerBound.x );
	pf( a.lowerBound.y );
	pf( a.upperBound.x );
	pf( a.upperBound.y );
	pc( c );
	printf( ")" );
}

// ------------------------------------------------------------------ configurations

#define CONFIG_COUNT 21

static b2DebugDraw make_draw( int config )
{
	b2DebugDraw d = b2DefaultDebugDraw();
	d.DrawPolygonFcn = DrawPolygon;
	d.DrawSolidPolygonFcn = DrawSolidPolygon;
	d.DrawCircleFcn = DrawCircle;
	d.DrawSolidCircleFcn = DrawSolidCircle;
	d.DrawSolidCapsuleFcn = DrawSolidCapsule;
	d.DrawLineFcn = DrawLine;
	d.DrawTransformFcn = DrawTransform;
	d.DrawPointFcn = DrawPoint;
	d.DrawStringFcn = DrawString;
	d.DrawBoundsFcn = DrawBounds;

	switch ( config )
	{
		case 0: break;
		case 1: d.drawShapes = false; break;
		case 2: d.drawContacts = true; break;
		case 3: d.drawContacts = true; d.drawAnchorA = true; break;
		case 4: d.drawChainNormals = true; break;
		case 5: d.drawJoints = true; break;
		case 6: d.drawJoints = true; d.drawJointExtras = true; break;
		case 7: d.drawBounds = true; break;
		case 8: d.drawMass = true; break;
		case 9: d.drawBodyNames = true; break;
		case 10: d.drawGraphColors = true; d.drawContacts = true; d.drawJoints = true; break;
		case 11: d.drawContacts = true; d.drawContactFeatures = true; break;
		case 12: d.drawContacts = true; d.drawContactNormals = true; break;
		case 13: d.drawContacts = true; d.drawContactForces = true; d.forceScale = 0.01f; break;
		case 14: d.drawContacts = true; d.drawFrictionForces = true; d.forceScale = 0.01f; break;
		case 15:
			d.drawContacts = true; d.drawContactNormals = true; d.drawContactForces = true;
			d.drawFrictionForces = true;
			break;
		case 16: d.drawIslands = true; break;
		case 17:
		case 18:
			d.drawContacts = true; d.drawAnchorA = true; d.drawChainNormals = true; d.drawJoints = true;
			d.drawJointExtras = true; d.drawBounds = true; d.drawMass = true; d.drawBodyNames = true;
			d.drawGraphColors = true; d.drawContactFeatures = true; d.drawContactNormals = true;
			d.drawContactForces = true; d.drawFrictionForces = true; d.drawIslands = true;
			d.jointScale = 2.0f; d.forceScale = 0.5f;
			if ( config == 18 )
			{
				d.drawingBounds = (b2AABB){ { -3.0f, -1.0f }, { 5.0f, 4.0f } };
			}
			break;
		case 19: d.drawingBounds = (b2AABB){ { 100.0f, 100.0f }, { 101.0f, 101.0f } }; break;
		case 20: d.drawingBounds = (b2AABB){ { 0.25f, 0.25f }, { 0.25f, 0.25f } }; break;
	}
	return d;
}

static void draw( const char* scene, b2WorldId w, int step, int config )
{
	printf( "(:draw \"%s\" %d %d", scene, step, config );
	b2DebugDraw d = make_draw( config );
	b2World_Draw( w, &d );
	printf( ")\n" );
}

// ------------------------------------------------------------------ building

static b2BodyId mk_body( b2WorldId w, b2BodyType type, double x, double y, float angle )
{
	b2BodyDef def = b2DefaultBodyDef();
	def.type = type;
	def.position = (b2Pos){ x, y };
	def.rotation = b2MakeRot( angle );
	return b2CreateBody( w, &def );
}

static b2BodyId mk_body_ex( b2WorldId w, b2BodyType type, double x, double y, float vx, float vy, float av,
							const char* name, bool awake, bool enabled, bool bullet )
{
	b2BodyDef def = b2DefaultBodyDef();
	def.type = type;
	def.position = (b2Pos){ x, y };
	def.linearVelocity = (b2Vec2){ vx, vy };
	def.angularVelocity = av;
	def.name = name;
	def.isAwake = awake;
	def.isEnabled = enabled;
	def.isBullet = bullet;
	return b2CreateBody( w, &def );
}

static void add_box( b2BodyId b, float hx, float hy, float density )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	sd.density = density;
	b2Polygon p = b2MakeBox( hx, hy );
	b2CreatePolygonShape( b, &sd, &p );
}

static void add_circle( b2BodyId b, float cx, float cy, float r, float density, uint32_t color, bool sensor )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	sd.density = density;
	sd.material.customColor = color;
	sd.isSensor = sensor;
	sd.enableSensorEvents = sensor;
	b2Circle c = { { cx, cy }, r };
	b2CreateCircleShape( b, &sd, &c );
}

static void add_capsule( b2BodyId b, float x1, float y1, float x2, float y2, float r )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Capsule c = { { x1, y1 }, { x2, y2 }, r };
	b2CreateCapsuleShape( b, &sd, &c );
}

static void add_rounded_box( b2BodyId b, float hx, float hy, float r )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Polygon p = b2MakeRoundedBox( hx, hy, r );
	b2CreatePolygonShape( b, &sd, &p );
}

static void add_offset_box( b2BodyId b, float hx, float hy, float cx, float cy, float angle )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Polygon p = b2MakeOffsetBox( hx, hy, (b2Vec2){ cx, cy }, b2MakeRot( angle ) );
	b2CreatePolygonShape( b, &sd, &p );
}

static void add_segment( b2BodyId b, float x1, float y1, float x2, float y2 )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Segment s = { { x1, y1 }, { x2, y2 } };
	b2CreateSegmentShape( b, &sd, &s );
}

static void add_chain( b2BodyId b, const float* xy, int n, bool loop, b2Vec2 ghost1, b2Vec2 ghost2 )
{
	b2Vec2 points[16];
	for ( int i = 0; i < n; ++i )
		points[i] = (b2Vec2){ xy[2 * i], xy[2 * i + 1] };
	b2ChainDef cd = b2DefaultChainDef();
	cd.points = points;
	cd.pointCount = n;
	cd.isLoop = loop;
	cd.ghost1 = ghost1;
	cd.ghost2 = ghost2;
	b2CreateChain( b, &cd );
}

static void set_frames( b2JointDef* base, b2BodyId a, b2BodyId b, float ax, float ay, float aangle, float bx,
						float by )
{
	base->bodyIdA = a;
	base->bodyIdB = b;
	base->localFrameA = (b2Transform){ { ax, ay }, b2MakeRot( aangle ) };
	base->localFrameB = (b2Transform){ { bx, by }, b2Rot_identity };
}

// ------------------------------------------------------------------ scenes

static void scene_bodies( void )
{
	b2WorldDef wd = b2DefaultWorldDef();
	b2WorldId w = b2CreateWorld( &wd );

	b2BodyId ground = mk_body( w, b2_staticBody, 0.0, -1.0, 0.0f );
	add_box( ground, 20.0f, 1.0f, 0.0f );
	add_segment( ground, -19.0f, 4.0f, -14.0f, 3.0f );

	b2BodyId chains = mk_body( w, b2_staticBody, 0.0, 0.0, 0.0f );
	float open[] = { -30.0f, 10.0f, -28.0f, 6.0f, -24.0f, 4.0f, -20.0f, 3.5f, -16.0f, 3.4f };
	add_chain( chains, open, 5, false, (b2Vec2){ -32.0f, 14.0f }, (b2Vec2){ -12.0f, 3.4f } );
	float square[] = { 24.0f, 0.0f, 28.0f, 0.0f, 28.0f, 4.0f, 24.0f, 4.0f };
	add_chain( chains, square, 4, true, (b2Vec2){ 0.0f, 0.0f }, (b2Vec2){ 0.0f, 0.0f } );

	add_circle( mk_body( w, b2_dynamicBody, -5.0, 0.5, 0.0f ), 0.0f, 0.0f, 0.5f, 1.0f, 0, false );
	add_capsule( mk_body( w, b2_dynamicBody, -3.0, 0.5, 0.0f ), -0.5f, 0.0f, 0.5f, 0.0f, 0.25f );
	add_box( mk_body_ex( w, b2_dynamicBody, 0.0, 0.5, 0.0f, 0.0f, 0.0f, "a-long-body-name", true, true, false ),
			 0.5f, 0.5f, 1.0f );
	add_rounded_box( mk_body( w, b2_dynamicBody, 2.0, 1.0, 0.3f ), 0.4f, 0.3f, 0.1f );
	b2BodyId multi = mk_body( w, b2_dynamicBody, 4.0, 1.0, 0.0f );
	add_offset_box( multi, 0.5f, 0.25f, 0.2f, 0.1f, 0.3f );
	add_circle( multi, -0.3f, 0.4f, 0.2f, 2.0f, 0, false );
	add_circle( mk_body_ex( w, b2_dynamicBody, 6.0, 0.5, 0.0f, 0.0f, 0.0f, "named", true, true, false ), 0.0f,
				0.0f, 0.5f, 1.0f, 0x123456, false );
	add_box( mk_body_ex( w, b2_kinematicBody, 0.0, 6.0, 1.0f, 0.0f, 0.5f, NULL, true, true, false ), 1.0f, 0.25f,
			 1.0f );
	add_circle( mk_body( w, b2_staticBody, 8.0, 1.0, 0.0f ), 0.0f, 0.0f, 1.0f, 1.0f, 0, true );
	add_box( mk_body_ex( w, b2_dynamicBody, 10.0, 3.0, 0.0f, 0.0f, 0.0f, NULL, true, false, false ), 0.5f, 0.5f,
			 1.0f );
	add_box( mk_body_ex( w, b2_dynamicBody, 12.0, 0.5, 0.0f, 0.0f, 0.0f, NULL, false, true, false ), 0.5f, 0.5f,
			 1.0f );
	add_circle( mk_body( w, b2_dynamicBody, 14.0, 5.0, 0.0f ), 0.0f, 0.0f, 0.5f, 0.0f, 0, false );
	add_circle( mk_body_ex( w, b2_dynamicBody, -10.0, 8.0, 0.0f, -100.0f, 0.0f, NULL, true, true, true ), 0.0f,
				0.0f, 0.1f, 1.0f, 0, false );
	add_box( mk_body_ex( w, b2_dynamicBody, -12.0, 10.0, 0.0f, -150.0f, 0.0f, NULL, true, true, false ), 0.1f,
			 0.1f, 1.0f );
	add_circle( mk_body_ex( w, b2_dynamicBody, 0.0, 40.0, 0.0f, 600.0f, 0.0f, NULL, true, true, false ), 0.0f,
				0.0f, 0.2f, 1.0f, 0, false );
	add_box( mk_body( w, b2_dynamicBody, 16.0, 0.5, 0.0f ), 0.5f, 0.5f, 1.0f );
	add_box( mk_body( w, b2_dynamicBody, 16.2, 1.5, 0.0f ), 0.5f, 0.5f, 1.0f );

	for ( int step = 1; step <= 30; ++step )
	{
		b2World_Step( w, 1.0f / 60.0f, 4 );
		draw( "bodies", w, step, 0 );
		if ( step == 1 || step == 30 )
		{
			for ( int k = 1; k < CONFIG_COUNT; ++k )
				draw( "bodies", w, step, k );
		}
	}
	b2DestroyWorld( w );
}

static b2BodyId joint_body( b2WorldId w, double x, double y )
{
	b2BodyId b = mk_body( w, b2_dynamicBody, x, y, 0.0f );
	add_box( b, 0.5f, 0.25f, 1.0f );
	return b;
}

static void scene_joints( double ox, double oy, const char* name )
{
	b2WorldDef wd = b2DefaultWorldDef();
	b2WorldId w = b2CreateWorld( &wd );

	b2BodyId ground = mk_body( w, b2_staticBody, ox, oy - 1.0, 0.0f );
	add_box( ground, 60.0f, 1.0f, 0.0f );

	double x = ox - 54.0;
	double y = oy + 4.0;
	float gx = -54.0f;

	{
		b2DistanceJointDef d = b2DefaultDistanceJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 7.0f, 0.0f, 0.2f, 0.1f );
		d.length = 2.0f;
		d.minLength = 1.0f;
		d.maxLength = 4.0f;
		d.enableLimit = true;
		d.enableSpring = true;
		d.hertz = 2.0f;
		d.dampingRatio = 0.5f;
		b2CreateDistanceJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2DistanceJointDef d = b2DefaultDistanceJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 7.0f, 0.0f, 0.0f, 0.0f );
		d.length = 2.5f;
		d.enableLimit = true;
		b2CreateDistanceJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2FilterJointDef d = b2DefaultFilterJointDef();
		b2BodyId a = joint_body( w, x, y );
		b2BodyId b = joint_body( w, x + 1.5, y );
		set_frames( &d.base, a, b, 0.1f, 0.0f, 0.0f, -0.1f, 0.0f );
		b2CreateFilterJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2MotorJointDef d = b2DefaultMotorJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.5f, 0.0f, 0.0f, 0.0f );
		d.linearHertz = 2.0f;
		d.linearDampingRatio = 0.7f;
		d.maxSpringForce = 50.0f;
		d.maxVelocityForce = 10.0f;
		b2CreateMotorJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2MoverJointDef d = b2DefaultMoverJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.0f, 0.0f, 0.0f, 0.0f );
		d.linearVelocity = (b2Vec2){ 0.5f, 0.0f };
		d.maxVelocityForce = (b2Vec2){ 100.0f, 100.0f };
		b2CreateMoverJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2PogoJointDef d = b2DefaultPogoJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 1.0f, 0.0f, 0.0f, -0.25f );
		d.normal = (b2Vec2){ 0.0f, 1.0f };
		d.hertz = 5.0f;
		d.dampingRatio = 0.7f;
		d.restLength = 3.0f;
		d.maxTensionForce = 100.0f;
		d.maxCompressionForce = 100.0f;
		b2CreatePogoJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2PrismaticJointDef d = b2DefaultPrismaticJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.0f, 0.5f, 0.0f, 0.0f );
		d.enableLimit = true;
		d.lowerTranslation = -1.0f;
		d.upperTranslation = 1.0f;
		d.enableSpring = true;
		d.hertz = 1.0f;
		d.targetTranslation = 0.5f;
		b2CreatePrismaticJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2PrismaticJointDef d = b2DefaultPrismaticJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.0f, -1.2f, 0.0f, 0.0f );
		b2CreatePrismaticJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2RevoluteJointDef d = b2DefaultRevoluteJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.0f, 0.2f, -0.5f, 0.0f );
		d.enableLimit = true;
		d.lowerAngle = -0.5f;
		d.upperAngle = 0.7f;
		d.enableSpring = true;
		d.hertz = 1.0f;
		d.targetAngle = 0.3f;
		b2CreateRevoluteJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2RevoluteJointDef d = b2DefaultRevoluteJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.0f, 0.0f, 0.5f, 0.0f );
		d.base.drawScale = 2.0f;
		b2CreateRevoluteJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2WeldJointDef d = b2DefaultWeldJointDef();
		b2BodyId a = joint_body( w, x, y );
		b2BodyId b = joint_body( w, x + 1.0, y );
		set_frames( &d.base, a, b, 0.5f, 0.0f, 0.1f, -0.5f, 0.0f );
		d.linearHertz = 5.0f;
		d.angularHertz = 5.0f;
		b2CreateWeldJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2WheelJointDef d = b2DefaultWheelJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.0f, 1.2f, 0.0f, 0.0f );
		d.enableLimit = true;
		d.lowerTranslation = -0.5f;
		d.upperTranslation = 0.5f;
		b2CreateWheelJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2WheelJointDef d = b2DefaultWheelJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.0f, 1.57f, 0.0f, 0.0f );
		b2CreateWheelJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2MotionLockJointDef d = b2DefaultMotionLockJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.0f, 0.3f, 0.0f, 0.0f );
		d.lockLinearY = true;
		b2CreateMotionLockJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		b2MotionLockJointDef d = b2DefaultMotionLockJointDef();
		set_frames( &d.base, ground, joint_body( w, x, y ), gx, 5.0f, 0.0f, 0.0f, 0.0f );
		d.lockLinearX = true;
		d.lockLinearY = true;
		b2CreateMotionLockJoint( w, &d );
	}
	x += 6.0; gx += 6.0f;
	{
		// a joint to a disabled body is not drawn
		b2BodyId off = mk_body_ex( w, b2_dynamicBody, x, y, 0.0f, 0.0f, 0.0f, NULL, true, false, false );
		add_box( off, 0.5f, 0.25f, 1.0f );
		b2RevoluteJointDef d = b2DefaultRevoluteJointDef();
		set_frames( &d.base, ground, off, gx, 5.0f, 0.0f, 0.0f, 0.0f );
		b2CreateRevoluteJoint( w, &d );
	}

	for ( int step = 1; step <= 20; ++step )
	{
		b2World_Step( w, 1.0f / 60.0f, 4 );
		draw( name, w, step, 0 );
		if ( step == 1 || step == 20 )
		{
			for ( int k = 1; k < CONFIG_COUNT; ++k )
				draw( name, w, step, k );
		}
	}
	b2DestroyWorld( w );
}

int main( void )
{
	scene_bodies();
	scene_joints( 0.0, 0.0, "joints" );
	scene_joints( 1000000.25, -2000000.5, "far" );
	return 0;
}
