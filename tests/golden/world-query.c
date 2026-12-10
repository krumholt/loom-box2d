// Golden data for src/world-query.lisp: world queries on static scenes (no
// stepping). For each scene this prints
//
//   (:scene NAME :world-def (...) :bodies (BODY ...))
//
// in the layout of scenes.c (tests/scenes.lisp builds the world from it), then
// one form per query, in order:
//
//   (:overlap-aabb (ox oy) (lx ly ux uy) (cat mask) BEHAVIOUR (SHAPE-ID ...) (nodes leaves))
//   (:overlap-shape (ox oy) ((x y) ...) radius (cat mask) BEHAVIOUR (SHAPE-ID ...) (nodes leaves))
//   (:cast-ray (ox oy) (tx ty) (cat mask) BEHAVIOUR (HIT ...) (nodes leaves))
//   (:cast-ray-closest (ox oy) (tx ty) (cat mask) (shape-id px py nx ny fraction nodes leaves hit))
//   (:cast-shape (ox oy) ((x y) ...) radius (tx ty) (cat mask) BEHAVIOUR (HIT ...) (nodes leaves))
//   (:cast-mover (ox oy) (c1x c1y c2x c2y radius) (tx ty) (cat mask) fraction)
//   (:collide-mover (ox oy) (c1x c1y c2x c2y radius) (cat mask) BEHAVIOUR (PLANE ...))
//   (:explode (mask px py radius falloff impulse) ((vx vy w awake) ...))
//
// HIT is (shape-id px py nx ny fraction returned) for each callback
// invocation, PLANE (shape-id nx ny offset px py hit returned). Shape ids are
// b2StoreShapeId values. Origins and positions are doubles. The callback
// behaviours are documented at cast_fcn / overlap_fcn / plane_fcn. :explode
// lists the velocity and awake flag of every scene body after the explosion
// (explosions accumulate).
#include "golden.h"

#include "box2d/box2d.h"
#include "box2d/math_functions.h"

#include <float.h>
#include <string.h>

// ------------------------------------------------------------------ printing (as scenes.c)

static void kf( const char* k, float x ) { printf( " :%s", k ); gf( x ); }
static void ki( const char* k, long long x ) { printf( " :%s", k ); gi( x ); }
static void ku( const char* k, unsigned long long x ) { printf( " :%s %llu", k, x ); }
static void kb( const char* k, int x ) { printf( " :%s", k ); gb( x ); }
static void kv( const char* k, b2Vec2 v ) { printf( " :%s (", k ); gf( v.x ); gf( v.y ); printf( ")" ); }
static void kp( const char* k, b2Pos p ) { printf( " :%s (", k ); gd( p.x ); gd( p.y ); printf( ")" ); }
static void kr( const char* k, b2Rot q ) { printf( " :%s (", k ); gf( q.c ); gf( q.s ); printf( ")" ); }

static void print_material( const char* k, b2SurfaceMaterial m )
{
	printf( " :%s (", k );
	kf( "friction", m.friction );
	kf( "restitution", m.restitution );
	kf( "rolling-resistance", m.rollingResistance );
	kf( "tangent-speed", m.tangentSpeed );
	ku( "user-material-id", m.userMaterialId );
	ku( "custom-color", m.customColor );
	printf( ")" );
}

static void print_filter( const char* k, b2Filter f )
{
	printf( " :%s (", k );
	ku( "category-bits", f.categoryBits );
	ku( "mask-bits", f.maskBits );
	ki( "group-index", f.groupIndex );
	printf( ")" );
}

static void print_world_def( const b2WorldDef* d )
{
	printf( " :world-def (" );
	kv( "gravity", d->gravity );
	kf( "restitution-threshold", d->restitutionThreshold );
	ki( "restitution-iterations", d->restitutionIterations );
	kb( "enable-restitution-propagation", d->enableRestitutionPropagation );
	kf( "hit-event-threshold", d->hitEventThreshold );
	kf( "contact-hertz", d->contactHertz );
	kf( "contact-damping-ratio", d->contactDampingRatio );
	kf( "contact-speed", d->contactSpeed );
	kf( "maximum-linear-speed", d->maximumLinearSpeed );
	kb( "enable-sleep", d->enableSleep );
	kb( "enable-continuous", d->enableContinuous );
	ki( "worker-count", d->workerCount );
	printf( " :capacity (" );
	ki( "static-shape-count", d->capacity.staticShapeCount );
	ki( "dynamic-shape-count", d->capacity.dynamicShapeCount );
	ki( "static-body-count", d->capacity.staticBodyCount );
	ki( "dynamic-body-count", d->capacity.dynamicBodyCount );
	ki( "contact-count", d->capacity.contactCount );
	ki( "arena-byte-count", d->capacity.arenaByteCount );
	printf( ")" );
	ki( "internal-value", d->internalValue );
	printf( ")\n" );
}

static void print_body_def( const b2BodyDef* d )
{
	printf( " :def (" );
	ki( "type", d->type );
	kp( "position", d->position );
	kr( "rotation", d->rotation );
	kv( "linear-velocity", d->linearVelocity );
	kf( "angular-velocity", d->angularVelocity );
	kf( "linear-damping", d->linearDamping );
	kf( "angular-damping", d->angularDamping );
	kf( "gravity-scale", d->gravityScale );
	kf( "sleep-threshold", d->sleepThreshold );
	kf( "safety-factor", d->safetyFactor );
	kb( "fixed-rotation", d->fixedRotation );
	kb( "enable-sleep", d->enableSleep );
	kb( "is-awake", d->isAwake );
	kb( "is-bullet", d->isBullet );
	kb( "is-enabled", d->isEnabled );
	kb( "allow-fast-rotation", d->allowFastRotation );
	kb( "enable-contact-recycling", d->enableContactRecycling );
	ki( "internal-value", d->internalValue );
	printf( ")" );
}

static void print_shape_def( const b2ShapeDef* d )
{
	printf( " :def (" );
	print_material( "material", d->material );
	kf( "density", d->density );
	print_filter( "filter", d->filter );
	kb( "enable-custom-filtering", d->enableCustomFiltering );
	kb( "is-sensor", d->isSensor );
	kb( "enable-sensor-events", d->enableSensorEvents );
	kb( "enable-contact-events", d->enableContactEvents );
	kb( "enable-hit-events", d->enableHitEvents );
	kb( "enable-pre-solve-events", d->enablePreSolveEvents );
	kb( "invoke-contact-creation", d->invokeContactCreation );
	kb( "update-body-mass", d->updateBodyMass );
	ki( "internal-value", d->internalValue );
	printf( ")" );
}

// ------------------------------------------------------------------ scene description

enum { SHAPE_POLYGON, SHAPE_CIRCLE, SHAPE_CAPSULE, SHAPE_SEGMENT };

typedef struct SceneShape
{
	int kind;
	b2ShapeDef def;
	b2Polygon polygon;
	b2Circle circle;
	b2Capsule capsule;
	b2Segment segment;
} SceneShape;

#define MAX_SHAPES 4
#define MAX_POINTS 32
#define MAX_BODIES 80

typedef struct SceneBody
{
	b2BodyDef def;
	int shapeCount;
	SceneShape shapes[MAX_SHAPES];
	int hasChain;
	b2ChainDef chain;
	b2Vec2 points[MAX_POINTS];
	b2SurfaceMaterial material;
	b2BodyId id;
} SceneBody;

static SceneBody g_bodies[MAX_BODIES];
static int g_bodyCount;
static b2Pos g_base;

static void print_scene_body( const SceneBody* b )
{
	printf( "  (:at-step 0" );
	print_body_def( &b->def );
	printf( "\n   :shapes (" );
	for ( int i = 0; i < b->shapeCount; ++i )
	{
		const SceneShape* sh = b->shapes + i;
		printf( "\n    (" );
		switch ( sh->kind )
		{
			case SHAPE_POLYGON:
			{
				const b2Polygon* p = &sh->polygon;
				printf( ":kind :polygon :geometry (:vertices (" );
				for ( int k = 0; k < p->count; ++k )
				{
					printf( "(" ); gf( p->vertices[k].x ); gf( p->vertices[k].y ); printf( ")" );
				}
				printf( ") :normals (" );
				for ( int k = 0; k < p->count; ++k )
				{
					printf( "(" ); gf( p->normals[k].x ); gf( p->normals[k].y ); printf( ")" );
				}
				printf( ")" );
				kv( "centroid", p->centroid );
				kf( "radius", p->radius );
				ki( "count", p->count );
				printf( ")" );
			}
			break;
			case SHAPE_CIRCLE:
				printf( ":kind :circle :geometry (" );
				kv( "center", sh->circle.center );
				kf( "radius", sh->circle.radius );
				printf( ")" );
				break;
			case SHAPE_CAPSULE:
				printf( ":kind :capsule :geometry (" );
				kv( "center1", sh->capsule.center1 );
				kv( "center2", sh->capsule.center2 );
				kf( "radius", sh->capsule.radius );
				printf( ")" );
				break;
			case SHAPE_SEGMENT:
				printf( ":kind :segment :geometry (" );
				kv( "point1", sh->segment.point1 );
				kv( "point2", sh->segment.point2 );
				printf( ")" );
				break;
		}
		print_shape_def( &sh->def );
		printf( ")" );
	}
	printf( ")\n   :chain " );
	if ( b->hasChain )
	{
		const b2ChainDef* c = &b->chain;
		printf( "(:points (" );
		for ( int k = 0; k < c->pointCount; ++k )
		{
			printf( "(" ); gf( c->points[k].x ); gf( c->points[k].y ); printf( ")" );
		}
		printf( ")" );
		ki( "point-count", c->pointCount );
		kv( "ghost1", c->ghost1 );
		kv( "ghost2", c->ghost2 );
		printf( " :materials (" );
		for ( int k = 0; k < c->materialCount; ++k )
		{
			print_material( "m", c->materials[k] );
		}
		printf( ")" );
		ki( "material-count", c->materialCount );
		print_filter( "filter", c->filter );
		kb( "is-loop", c->isLoop );
		kb( "enable-sensor-events", c->enableSensorEvents );
		ki( "internal-value", c->internalValue );
		printf( ")" );
	}
	else
	{
		printf( "nil" );
	}
	printf( ")\n" );
}

static void create_scene_body( b2WorldId worldId, SceneBody* b )
{
	b->id = b2CreateBody( worldId, &b->def );
	for ( int i = 0; i < b->shapeCount; ++i )
	{
		SceneShape* sh = b->shapes + i;
		switch ( sh->kind )
		{
			case SHAPE_POLYGON:
				b2CreatePolygonShape( b->id, &sh->def, &sh->polygon );
				break;
			case SHAPE_CIRCLE:
				b2CreateCircleShape( b->id, &sh->def, &sh->circle );
				break;
			case SHAPE_CAPSULE:
				b2CreateCapsuleShape( b->id, &sh->def, &sh->capsule );
				break;
			case SHAPE_SEGMENT:
				b2CreateSegmentShape( b->id, &sh->def, &sh->segment );
				break;
		}
	}
	if ( b->hasChain )
	{
		b2CreateChain( b->id, &b->chain );
	}
}

// ------------------------------------------------------------------ scene generation

static SceneBody* add_body( b2BodyType type, double x, double y, float angle )
{
	SceneBody* b = g_bodies + g_bodyCount++;
	memset( b, 0, sizeof *b );
	b->def = b2DefaultBodyDef();
	b->def.type = type;
	b->def.position = (b2Pos){ g_base.x + x, g_base.y + y };
	b->def.rotation = b2MakeRot( angle );
	return b;
}

static SceneShape* add_shape( SceneBody* b, int kind )
{
	SceneShape* sh = b->shapes + b->shapeCount++;
	sh->kind = kind;
	sh->def = b2DefaultShapeDef();
	return sh;
}

static b2Filter random_filter( void )
{
	b2Filter f = b2DefaultFilter();
	if ( grand() % 3 == 0 )
	{
		f.categoryBits = 1ull << ( grand() % 4 );
	}
	if ( grand() % 3 == 0 )
	{
		f.maskBits = 1 + grand() % 15;
	}
	return f;
}

static void add_random_shape( SceneBody* b )
{
	int kind = (int)( grand() % 4 );
	SceneShape* sh = add_shape( b, kind );
	b2Vec2 c = { gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) };
	switch ( kind )
	{
		case SHAPE_POLYGON:
			if ( grand() & 1 )
			{
				float radius = ( grand() & 1 ) ? gfrand( 0.05f, 0.3f ) : 0.0f;
				sh->polygon = b2MakeOffsetRoundedBox( gfrand( 0.2f, 1.5f ), gfrand( 0.2f, 1.5f ), c,
													  b2MakeRot( gfrand( -3.0f, 3.0f ) ), radius );
			}
			else
			{
				b2Vec2 pts[8];
				int n = 3 + (int)( grand() % 6 );
				for ( int i = 0; i < n; ++i )
				{
					pts[i] = (b2Vec2){ c.x + gfrand( -1.0f, 1.0f ), c.y + gfrand( -1.0f, 1.0f ) };
				}
				b2Hull hull = b2ComputeHull( pts, n );
				if ( hull.count < 3 )
				{
					sh->polygon = b2MakeSquare( 0.5f );
				}
				else
				{
					sh->polygon = b2MakePolygon( &hull, ( grand() & 3 ) == 0 ? 0.1f : 0.0f );
				}
			}
			break;
		case SHAPE_CIRCLE:
			sh->circle = (b2Circle){ c, gfrand( 0.1f, 1.2f ) };
			break;
		case SHAPE_CAPSULE:
			sh->capsule = (b2Capsule){ c, { c.x + gfrand( -1.5f, 1.5f ), c.y + gfrand( -1.5f, 1.5f ) },
									   gfrand( 0.1f, 0.6f ) };
			break;
		case SHAPE_SEGMENT:
			sh->segment = (b2Segment){ c, { c.x + gfrand( -2.0f, 2.0f ), c.y + gfrand( -2.0f, 2.0f ) } };
			break;
	}
	sh->def.density = gfrand( 0.5f, 3.0f );
	sh->def.filter = random_filter();
	sh->def.isSensor = ( grand() % 7 ) == 0;
	sh->def.enableSensorEvents = sh->def.isSensor || ( grand() & 1 );
}

static void build_scene( void )
{
	g_bodyCount = 0;

	// Ground: a box and a segment on one static body
	SceneBody* ground = add_body( b2_staticBody, 0.0, -1.0, 0.0f );
	SceneShape* sh = add_shape( ground, SHAPE_POLYGON );
	sh->polygon = b2MakeBox( 20.0f, 1.0f );
	sh = add_shape( ground, SHAPE_SEGMENT );
	sh->segment = (b2Segment){ { -20.0f, 8.0f }, { -14.0f, 3.0f } };
	sh->def.filter.categoryBits = 2;

	// A chain loop (a valley) and an open chain
	SceneBody* loop = add_body( b2_staticBody, 0.0, 0.0, 0.0f );
	{
		b2Vec2 pts[] = { { -18.0f, 20.0f }, { -18.0f, 12.0f }, { -12.0f, 10.0f }, { -9.0f, 13.0f },
						 { -6.0f, 11.0f }, { -6.0f, 20.0f } };
		int n = (int)( sizeof pts / sizeof pts[0] );
		for ( int i = 0; i < n; ++i )
		{
			loop->points[n - 1 - i] = pts[i];
		}
		loop->hasChain = 1;
		loop->chain = b2DefaultChainDef();
		loop->chain.points = loop->points;
		loop->chain.pointCount = n;
		loop->material = b2DefaultSurfaceMaterial();
		loop->chain.materials = &loop->material;
		loop->chain.materialCount = 1;
		loop->chain.isLoop = true;
	}
	SceneBody* open = add_body( b2_staticBody, 10.0, 14.0, 0.3f );
	{
		int n = 7;
		for ( int i = 0; i < n; ++i )
		{
			open->points[i] = (b2Vec2){ 1.5f * i - 4.0f, ( i & 1 ) ? 0.5f : -0.5f };
		}
		open->hasChain = 1;
		open->chain = b2DefaultChainDef();
		open->chain.points = open->points;
		open->chain.pointCount = n;
		open->material = b2DefaultSurfaceMaterial();
		open->chain.materials = &open->material;
		open->chain.materialCount = 1;
		open->chain.isLoop = false;
		open->chain.ghost1 = (b2Vec2){ -5.5f, -1.0f };
		open->chain.ghost2 = (b2Vec2){ 6.0f, 1.0f };
		open->chain.filter.categoryBits = 4;
	}

	// Random bodies
	for ( int k = 0; k < 40; ++k )
	{
		uint32_t r = grand() % 10;
		b2BodyType type = r < 3 ? b2_staticBody : ( r < 5 ? b2_kinematicBody : b2_dynamicBody );
		SceneBody* b = add_body( type, gfrand( -16.0f, 16.0f ), gfrand( 0.5f, 18.0f ), gfrand( -3.0f, 3.0f ) );
		if ( type != b2_staticBody )
		{
			b->def.linearVelocity = (b2Vec2){ gfrand( -2.0f, 2.0f ), gfrand( -2.0f, 2.0f ) };
			b->def.angularVelocity = gfrand( -1.0f, 1.0f );
		}
		if ( type == b2_dynamicBody && ( grand() % 4 ) == 0 )
		{
			b->def.isAwake = false;
		}
		if ( ( grand() % 15 ) == 0 )
		{
			b->def.isEnabled = false;
		}
		int shapeCount = 1 + (int)( grand() % 3 );
		for ( int i = 0; i < shapeCount; ++i )
		{
			add_random_shape( b );
		}
	}
}

// ------------------------------------------------------------------ callbacks

static int g_behaviour;
static int g_calls;

static b2QueryFilter random_query_filter( void )
{
	b2QueryFilter f = b2DefaultQueryFilter();
	if ( grand() & 1 )
	{
		f.categoryBits = 1ull << ( grand() % 4 );
		f.maskBits = ( grand() & 1 ) ? UINT64_MAX : 1 + grand() % 15;
	}
	return f;
}

static void print_filter_q( b2QueryFilter f ) { printf( " (%llu %llu)", (unsigned long long)f.categoryBits, (unsigned long long)f.maskBits ); }
static void print_pos( b2Pos p ) { printf( " (" ); gd( p.x ); gd( p.y ); printf( ")" ); }
static void print_vec( b2Vec2 v ) { printf( " (" ); gf( v.x ); gf( v.y ); printf( ")" ); }
static void print_id( b2ShapeId id ) { printf( " %llu", (unsigned long long)b2StoreShapeId( id ) ); }

// Overlap behaviours: 0 continue, 1 stop at the first, 2 stop at the third
static bool overlap_fcn( b2ShapeId id, void* context )
{
	(void)context;
	print_id( id );
	g_calls += 1;
	switch ( g_behaviour )
	{
		case 1: return false;
		case 2: return g_calls < 3;
		default: return true;
	}
}

// Cast behaviours: 0 continue (1), 1 closest (fraction), 2 terminate (0),
// 3 skip shapes with odd index1 (-1) else clip, 4 terminate at the third call
// else continue, 5 clip to 0.5, 6 return 2 (ignored)
static float cast_fcn( b2ShapeId id, b2Pos point, b2Vec2 normal, float fraction, void* context )
{
	(void)context;
	float result;
	g_calls += 1;
	switch ( g_behaviour )
	{
		case 0: result = 1.0f; break;
		case 1: result = fraction; break;
		case 2: result = 0.0f; break;
		case 3: result = ( id.index1 & 1 ) ? -1.0f : fraction; break;
		case 4: result = g_calls >= 3 ? 0.0f : 1.0f; break;
		case 5: result = 0.5f; break;
		default: result = 2.0f; break;
	}
	printf( " (" );
	print_id( id );
	gd( point.x ); gd( point.y ); gf( normal.x ); gf( normal.y ); gf( fraction ); gf( result );
	printf( ")" );
	return result;
}

// Plane behaviours: 0 continue, 1 stop at the first
static bool plane_fcn( b2ShapeId id, const b2PlaneResult* plane, void* context )
{
	(void)context;
	bool result = g_behaviour == 1 ? false : true;
	printf( " (" );
	print_id( id );
	gf( plane->plane.normal.x ); gf( plane->plane.normal.y ); gf( plane->plane.offset );
	gf( plane->point.x ); gf( plane->point.y ); gb( plane->hit ); gb( result );
	printf( ")" );
	return result;
}

static void print_stats( b2TreeStats s ) { printf( ") (%d %d))\n", s.nodeVisits, s.leafVisits ); }

static b2Pos random_origin( void )
{
	return (b2Pos){ g_base.x + gfrand( -18.0f, 18.0f ), g_base.y + gfrand( -3.0f, 20.0f ) };
}

static b2ShapeProxy random_proxy( void )
{
	b2Vec2 pts[8];
	int n = 1 + (int)( grand() % 8 );
	for ( int i = 0; i < n; ++i )
	{
		pts[i] = (b2Vec2){ gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) };
	}
	float radius = ( n == 1 || ( grand() & 1 ) ) ? gfrand( 0.05f, 1.0f ) : 0.0f;
	if ( n > 2 )
	{
		b2Hull hull = b2ComputeHull( pts, n );
		if ( hull.count >= 3 )
		{
			return b2MakeProxy( hull.points, hull.count, radius );
		}
		n = 2;
	}
	return b2MakeProxy( pts, n, radius );
}

static void print_proxy( const b2ShapeProxy* p )
{
	printf( " (" );
	for ( int i = 0; i < p->count; ++i )
	{
		printf( "(" ); gf( p->points[i].x ); gf( p->points[i].y ); printf( ")" );
	}
	printf( ")" );
	gf( p->radius );
}

static b2Capsule random_mover( void )
{
	float h = gfrand( 0.0f, 1.0f );
	b2Vec2 c = { gfrand( -0.5f, 0.5f ), gfrand( -0.5f, 0.5f ) };
	return (b2Capsule){ { c.x, c.y - h }, { c.x, c.y + h }, gfrand( 0.2f, 0.8f ) };
}

static void print_capsule( b2Capsule c )
{
	printf( " (" );
	gf( c.center1.x ); gf( c.center1.y ); gf( c.center2.x ); gf( c.center2.y ); gf( c.radius );
	printf( ")" );
}

// ------------------------------------------------------------------ queries

static void run_queries( b2WorldId worldId, int count )
{
	for ( int q = 0; q < count; ++q )
	{
		// overlap AABB
		{
			b2Pos origin = random_origin();
			b2AABB box;
			box.lowerBound = (b2Vec2){ gfrand( -4.0f, 0.0f ), gfrand( -4.0f, 0.0f ) };
			box.upperBound = (b2Vec2){ box.lowerBound.x + gfrand( 0.0f, 6.0f ), box.lowerBound.y + gfrand( 0.0f, 6.0f ) };
			b2QueryFilter filter = random_query_filter();
			g_behaviour = (int)( grand() % 3 );
			g_calls = 0;
			printf( "(:overlap-aabb" );
			print_pos( origin );
			printf( " (" ); gf( box.lowerBound.x ); gf( box.lowerBound.y ); gf( box.upperBound.x ); gf( box.upperBound.y ); printf( ")" );
			print_filter_q( filter );
			printf( " %d (", g_behaviour );
			b2TreeStats s = b2World_OverlapAABB( worldId, origin, box, filter, overlap_fcn, NULL );
			print_stats( s );
		}

		// overlap shape
		{
			b2Pos origin = random_origin();
			b2ShapeProxy proxy = random_proxy();
			b2QueryFilter filter = random_query_filter();
			g_behaviour = (int)( grand() % 3 );
			g_calls = 0;
			printf( "(:overlap-shape" );
			print_pos( origin );
			print_proxy( &proxy );
			print_filter_q( filter );
			printf( " %d (", g_behaviour );
			b2TreeStats s = b2World_OverlapShape( worldId, origin, &proxy, filter, overlap_fcn, NULL );
			print_stats( s );
		}

		// cast ray
		{
			b2Pos origin = random_origin();
			b2Vec2 translation = { gfrand( -30.0f, 30.0f ), gfrand( -30.0f, 30.0f ) };
			if ( q % 10 == 0 )
			{
				translation = (b2Vec2){ 0.0f, -25.0f };
			}
			b2QueryFilter filter = random_query_filter();
			g_behaviour = (int)( grand() % 7 );
			g_calls = 0;
			printf( "(:cast-ray" );
			print_pos( origin );
			print_vec( translation );
			print_filter_q( filter );
			printf( " %d (", g_behaviour );
			b2TreeStats s = b2World_CastRay( worldId, origin, translation, filter, cast_fcn, NULL );
			print_stats( s );

			b2RayResult r = b2World_CastRayClosest( worldId, origin, translation, filter );
			printf( "(:cast-ray-closest" );
			print_pos( origin );
			print_vec( translation );
			print_filter_q( filter );
			printf( " (" );
			print_id( r.shapeId );
			gd( r.point.x ); gd( r.point.y ); gf( r.normal.x ); gf( r.normal.y ); gf( r.fraction );
			gi( r.nodeVisits ); gi( r.leafVisits ); gb( r.hit );
			printf( "))\n" );
		}

		// cast shape
		{
			b2Pos origin = random_origin();
			b2ShapeProxy proxy = random_proxy();
			b2Vec2 translation = { gfrand( -20.0f, 20.0f ), gfrand( -20.0f, 20.0f ) };
			b2QueryFilter filter = random_query_filter();
			g_behaviour = (int)( grand() % 7 );
			g_calls = 0;
			printf( "(:cast-shape" );
			print_pos( origin );
			print_proxy( &proxy );
			print_vec( translation );
			print_filter_q( filter );
			printf( " %d (", g_behaviour );
			b2TreeStats s = b2World_CastShape( worldId, origin, &proxy, translation, filter, cast_fcn, NULL );
			print_stats( s );
		}

		// cast mover
		{
			b2Pos origin = random_origin();
			b2Capsule mover = random_mover();
			b2Vec2 translation = { gfrand( -15.0f, 15.0f ), gfrand( -15.0f, 15.0f ) };
			b2QueryFilter filter = random_query_filter();
			float fraction = b2World_CastMover( worldId, origin, &mover, translation, filter );
			printf( "(:cast-mover" );
			print_pos( origin );
			print_capsule( mover );
			print_vec( translation );
			print_filter_q( filter );
			gf( fraction );
			printf( ")\n" );
		}

		// collide mover
		{
			b2Pos origin = random_origin();
			b2Capsule mover = random_mover();
			mover.radius += 1.0f;
			b2QueryFilter filter = random_query_filter();
			g_behaviour = (int)( grand() % 2 );
			printf( "(:collide-mover" );
			print_pos( origin );
			print_capsule( mover );
			print_filter_q( filter );
			printf( " %d (", g_behaviour );
			b2World_CollideMover( worldId, origin, &mover, filter, plane_fcn, NULL );
			printf( "))\n" );
		}
	}
}

static void run_explosions( b2WorldId worldId, int count )
{
	for ( int k = 0; k < count; ++k )
	{
		b2ExplosionDef def = b2DefaultExplosionDef();
		def.position = random_origin();
		def.radius = ( k % 5 == 0 ) ? 0.0f : gfrand( 0.0f, 8.0f );
		def.falloff = ( k % 3 == 0 ) ? 0.0f : gfrand( 0.0f, 4.0f );
		def.impulsePerLength = gfrand( -5.0f, 10.0f );
		if ( k % 4 == 1 )
		{
			def.maskBits = 1 + grand() % 15;
		}
		b2World_Explode( worldId, &def );
		printf( "(:explode (%llu", (unsigned long long)def.maskBits );
		gd( def.position.x ); gd( def.position.y ); gf( def.radius ); gf( def.falloff ); gf( def.impulsePerLength );
		printf( ") (" );
		for ( int i = 0; i < g_bodyCount; ++i )
		{
			b2BodyId id = g_bodies[i].id;
			b2Vec2 v = b2Body_GetLinearVelocity( id );
			printf( "(" );
			gf( v.x ); gf( v.y ); gf( b2Body_GetAngularVelocity( id ) ); gb( b2Body_IsAwake( id ) );
			printf( ")" );
		}
		printf( "))\n" );
	}
}

static void run_scene( const char* name, b2Pos base, int queryCount )
{
	g_base = base;
	build_scene();
	b2WorldDef worldDef = b2DefaultWorldDef();
	printf( "(:scene \"%s\"\n", name );
	print_world_def( &worldDef );
	printf( " :bodies (\n" );
	for ( int i = 0; i < g_bodyCount; ++i )
	{
		print_scene_body( g_bodies + i );
	}
	printf( "))\n" );

	b2WorldId worldId = b2CreateWorld( &worldDef );
	for ( int i = 0; i < g_bodyCount; ++i )
	{
		create_scene_body( worldId, g_bodies + i );
	}
	run_queries( worldId, queryCount );
	run_explosions( worldId, 12 );
	b2DestroyWorld( worldId );
	printf( "(:end)\n" );
}

int main( void )
{
	run_scene( "near", (b2Pos){ 0.0, 0.0 }, 120 );
	run_scene( "offset", (b2Pos){ 1234.5678, -987.125 }, 60 );
	run_scene( "far", (b2Pos){ 1.0e7 + 0.37, -3.3e6 + 0.11 }, 60 );
	return 0;
}
