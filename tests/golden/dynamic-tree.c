// Golden data for src/dynamic-tree.lisp: runs scripted and random operation
// sequences on box2d's dynamic tree and prints every operation with its inputs
// and results, full tree state dumps, and the callback visit sequences of
// queries and casts. The Lisp test replays the file line by line.
//
// Line formats (all on one line each):
//   (tree CAP)                                     new tree
//   (create LX LY UX UY CAT USER MOVED => ID)
//   (destroy ID) (move ID LX LY UX UY MOVED) (enlarge ID LX LY UX UY)
//   (mark ID LX LY UX UY) (mark-serial ID) (refit) (clear-moved)
//   (set-cat ID CAT) (rebuild FULL => N) (gather => (ID ...))
//   (state NODE-END NODE-CAP PAIR-FREE PROXY-COUNT PROXY-CAP PROXY-FREE DFS REBUILD-CAP SWAP
//          ((LX LY UX UY FLAGS HEIGHT PARENT) ...)       nodes below NODE-END
//          ((USER CAT NODE NEXT) ...))                    every proxy slot
//   (info HEIGHT AREA-RATIO RLX RLY RUX RUY PROXY-COUNT HAS-MOVED NEEDS-REBUILD)
//   (proxy ID USER CAT LX LY UX UY)
//   (query ALL LX LY UX UY MASK STOP => ((ID USER) ...) NODE-VISITS LEAF-VISITS)
//      STOP: the callback returns false on visit number STOP (1-based), -1 never
//   (ray OX OY TX TY MAXF MASK MODE => ((ID USER INPUT-MAXF RETURNED) ...) NV LV)
//   (box LX LY UX UY TX TY MAXF MASK MODE => ((ID USER INPUT-MAXF RETURNED) ...) NV LV)
#include "golden.h"

#include "aabb.h"
#include "dynamic_tree.h"

#include "box2d/collision.h"
#include "box2d/math_functions.h"

#include <stdbool.h>
#include <stdlib.h>

static b2DynamicTree* T = NULL;

static void gu( uint64_t x ) { printf( " %llu", (unsigned long long)x ); }
static void gbox( b2AABB b ) { gf( b.lowerBound.x ); gf( b.lowerBound.y ); gf( b.upperBound.x ); gf( b.upperBound.y ); }
static b2AABB box( float lx, float ly, float ux, float uy ) { return (b2AABB){ { lx, ly }, { ux, uy } }; }

static b2AABB randBox( float range, float minHalf, float maxHalf )
{
	float x = gfrand( -range, range );
	float y = gfrand( -range, range );
	float hx = gfrand( minHalf, maxHalf );
	float hy = gfrand( minHalf, maxHalf );
	return box( x - hx, y - hy, x + hx, y + hy );
}

static b2AABB grow( b2AABB a, float m )
{
	return box( a.lowerBound.x - m, a.lowerBound.y - m, a.upperBound.x + m, a.upperBound.y + m );
}

// ------------------------------------------------------------------ operations

static void opTree( int cap )
{
	if ( T != NULL ) b2DestroyDynamicTree( T );
	T = b2CreateDynamicTree( cap );
	printf( "(tree" ); gi( cap ); printf( ")\n" );
}

static int opCreate( b2AABB b, uint64_t cat, uint64_t user, bool moved )
{
	int id = b2CreateTreeProxyInternal( T, b, cat, user, moved );
	printf( "(create" ); gbox( b ); gu( cat ); gu( user ); gb( moved ); printf( " =>" ); gi( id ); printf( ")\n" );
	return id;
}

static void opDestroy( int id ) { b2DestroyTreeProxy( T, id ); printf( "(destroy" ); gi( id ); printf( ")\n" ); }

static void opMove( int id, b2AABB b, bool moved )
{
	b2DynamicTree_MoveProxyInternal( T, id, b, moved );
	printf( "(move" ); gi( id ); gbox( b ); gb( moved ); printf( ")\n" );
}

static void opEnlarge( int id, b2AABB b )
{
	b2DynamicTree_EnlargeProxy( T, id, b );
	printf( "(enlarge" ); gi( id ); gbox( b ); printf( ")\n" );
}

static void opMark( int id, b2AABB b )
{
	b2DynamicTree_MarkProxyMoved( T, id, b );
	printf( "(mark" ); gi( id ); gbox( b ); printf( ")\n" );
}

static void opMarkSerial( int id ) { b2DynamicTree_MarkProxyMovedSerial( T, id ); printf( "(mark-serial" ); gi( id ); printf( ")\n" ); }
static void opRefit( void ) { b2DynamicTree_Refit( T ); printf( "(refit)\n" ); }
static void opClear( void ) { b2DynamicTree_ClearMoved( T ); printf( "(clear-moved)\n" ); }
static void opSetCat( int id, uint64_t cat ) { b2DynamicTree_SetCategoryBits( T, id, cat ); printf( "(set-cat" ); gi( id ); gu( cat ); printf( ")\n" ); }

static void opRebuild( bool full )
{
	int n = b2DynamicTree_Rebuild( T, full );
	printf( "(rebuild" ); gb( full ); printf( " =>" ); gi( n ); printf( ")\n" );
}

static void opGather( void )
{
	int* ids = malloc( sizeof( int ) * ( T->proxyCapacity + 1 ) );
	int n = b2DynamicTree_GatherMovedProxies( T, ids );
	printf( "(gather => (" );
	for ( int i = 0; i < n; ++i ) gi( ids[i] );
	printf( "))\n" );
	free( ids );
}

static void opState( void )
{
	printf( "(state" );
	gi( T->nodeEnd ); gi( T->nodeCapacity ); gi( T->pairFreeList ); gi( T->proxyCount ); gi( T->proxyCapacity );
	gi( T->proxyFreeList ); gb( T->dfsOrdered ); gi( T->rebuildCapacity ); gb( T->swapNodes != NULL );
	printf( " (" );
	for ( int i = 0; i < T->nodeEnd; ++i )
	{
		const b2TreeNode* n = T->nodes + i;
		printf( "(" ); gbox( n->aabb ); gi( n->flagIndex ); gi( n->height ); gi( T->parents[i] ); printf( ")" );
	}
	printf( ") (" );
	for ( int i = 0; i < T->proxyCapacity; ++i )
	{
		const b2TreeProxy* p = T->proxies + i;
		printf( "(" ); gu( p->userData ); gu( p->categoryBits ); gi( p->node ); gi( p->next ); printf( ")" );
	}
	printf( "))\n" );
}

static void opInfo( void )
{
	printf( "(info" );
	gi( b2DynamicTree_GetHeight( T ) );
	gf( b2DynamicTree_GetAreaRatio( T ) );
	gbox( b2DynamicTree_GetRootBounds( T ) );
	gi( b2DynamicTree_GetProxyCount( T ) );
	gb( b2HasTreeMoved( T ) );
	gb( b2NeedsRebuild( T ) );
	printf( ")\n" );
}

static void opProxy( int id )
{
	printf( "(proxy" ); gi( id ); gu( b2DynamicTree_GetUserData( T, id ) ); gu( b2DynamicTree_GetCategoryBits( T, id ) );
	gbox( b2DynamicTree_GetProxyBounds( T, id ) ); printf( ")\n" );
}

// ------------------------------------------------------------------ queries

typedef struct QueryContext
{
	int stop;
	int count;
	int ids[4096];
	uint64_t users[4096];
} QueryContext;

static QueryContext qc;

static bool QueryCallback( int proxyId, uint64_t userData, void* context )
{
	QueryContext* c = context;
	c->ids[c->count] = proxyId;
	c->users[c->count] = userData;
	c->count += 1;
	return c->count != c->stop;
}

static void opQuery( bool all, b2AABB b, uint64_t mask, int stop )
{
	qc.stop = stop;
	qc.count = 0;
	b2TreeStats s = all ? b2DynamicTree_OverlapAABBAll( T, b, QueryCallback, &qc )
						: b2DynamicTree_OverlapAABB( T, b, mask, QueryCallback, &qc );
	printf( "(query" ); gb( all ); gbox( b ); gu( mask ); gi( stop ); printf( " => (" );
	for ( int i = 0; i < qc.count; ++i ) { printf( "(" ); gi( qc.ids[i] ); gu( qc.users[i] ); printf( ")" ); }
	printf( ")" ); gi( s.nodeVisits ); gi( s.leafVisits ); printf( ")\n" );
}

// ------------------------------------------------------------------ casts

typedef struct CastContext
{
	int mode;
	int count;
	int ids[4096];
	uint64_t users[4096];
	float inMax[4096];
	float ret[4096];
} CastContext;

static CastContext cc;

static float RayBoxFraction( b2AABB b, b2Vec2 origin, b2Vec2 translation )
{
	b2CastOutput output = b2AABB_RayCast( b, origin, b2Add( origin, translation ) );
	return output.hit ? output.fraction : -1.0f;
}

static float BoxCastFraction( b2AABB b, const b2BoxCastInput* input )
{
	b2Vec2 extents = b2AABB_Extents( input->box );
	b2AABB grown = { b2Sub( b.lowerBound, extents ), b2Add( b.upperBound, extents ) };
	return RayBoxFraction( grown, b2AABB_Center( input->box ), input->translation );
}

// mode 0 closest hit, 1 return maxFraction, 2 return -1, 3 closest but stop on the
// third visit, 4 halve maxFraction, 5 return 2 * maxFraction (ignored by the tree)
static float Respond( float fraction, float maxFraction )
{
	switch ( cc.mode )
	{
		case 0: return fraction;
		case 1: return maxFraction;
		case 2: return -1.0f;
		case 3: return cc.count == 3 ? 0.0f : fraction;
		case 4: return 0.5f * maxFraction;
		default: return 2.0f * maxFraction;
	}
}

static float RayCallback( const b2RayCastInput* input, int proxyId, uint64_t userData, void* context )
{
	(void)context;
	float fraction = RayBoxFraction( b2DynamicTree_GetProxyBounds( T, proxyId ), input->origin, input->translation );
	cc.ids[cc.count] = proxyId;
	cc.users[cc.count] = userData;
	cc.inMax[cc.count] = input->maxFraction;
	cc.count += 1;
	float r = Respond( fraction, input->maxFraction );
	cc.ret[cc.count - 1] = r;
	return r;
}

static float BoxCallback( const b2BoxCastInput* input, int proxyId, uint64_t userData, void* context )
{
	(void)context;
	float fraction = BoxCastFraction( b2DynamicTree_GetProxyBounds( T, proxyId ), input );
	cc.ids[cc.count] = proxyId;
	cc.users[cc.count] = userData;
	cc.inMax[cc.count] = input->maxFraction;
	cc.count += 1;
	float r = Respond( fraction, input->maxFraction );
	cc.ret[cc.count - 1] = r;
	return r;
}

static void printVisits( b2TreeStats s )
{
	printf( " => (" );
	for ( int i = 0; i < cc.count; ++i )
	{
		printf( "(" ); gi( cc.ids[i] ); gu( cc.users[i] ); gf( cc.inMax[i] ); gf( cc.ret[i] ); printf( ")" );
	}
	printf( ")" ); gi( s.nodeVisits ); gi( s.leafVisits ); printf( ")\n" );
}

static void opRay( b2Vec2 origin, b2Vec2 translation, float maxFraction, uint64_t mask, int mode )
{
	cc.mode = mode;
	cc.count = 0;
	b2RayCastInput input = { origin, translation, maxFraction };
	b2TreeStats s = b2DynamicTree_CastRay( T, &input, mask, RayCallback, NULL );
	printf( "(ray" ); gf( origin.x ); gf( origin.y ); gf( translation.x ); gf( translation.y ); gf( maxFraction );
	gu( mask ); gi( mode );
	printVisits( s );
}

static void opBoxCast( b2AABB b, b2Vec2 translation, float maxFraction, uint64_t mask, int mode )
{
	cc.mode = mode;
	cc.count = 0;
	b2BoxCastInput input = { b, translation, maxFraction };
	b2TreeStats s = b2DynamicTree_CastBox( T, &input, mask, BoxCallback, NULL );
	printf( "(box" ); gbox( b ); gf( translation.x ); gf( translation.y ); gf( maxFraction ); gu( mask ); gi( mode );
	printVisits( s );
}

// A batch of queries and casts over [-range, range]^2
static void probe( int n, float range, uint64_t mask )
{
	for ( int i = 0; i < n; ++i )
	{
		opQuery( false, randBox( range, 0.5f, 0.2f * range ), mask, -1 );
		b2Vec2 o = { gfrand( -1.2f * range, 1.2f * range ), gfrand( -1.2f * range, 1.2f * range ) };
		float angle = gfrand( -3.14159265f, 3.14159265f );
		float length = gfrand( 0.5f * range, 2.5f * range );
		b2Vec2 t = { length * cosf( angle ), length * sinf( angle ) };
		opRay( o, t, 1.0f, mask, i % 6 );
		b2Vec2 h = { gfrand( 0.1f, 0.1f * range ), gfrand( 0.1f, 0.1f * range ) };
		opBoxCast( box( o.x - h.x, o.y - h.y, o.x + h.x, o.y + h.y ), t, 1.0f, mask, ( i + 3 ) % 6 );
	}
}

static const uint64_t ALL = UINT64_MAX;

// ------------------------------------------------------------------ scenarios

static void scenarioEmpty( void )
{
	opTree( 0 );
	opState();
	opInfo();
	opQuery( false, box( -10, -10, 10, 10 ), ALL, -1 );
	opQuery( true, box( -10, -10, 10, 10 ), ALL, -1 );
	opRay( (b2Vec2){ -5, 0 }, (b2Vec2){ 10, 0 }, 1.0f, ALL, 0 );
	opBoxCast( box( -1, -1, 1, 1 ), (b2Vec2){ 10, 0 }, 1.0f, ALL, 0 );
	opRebuild( true );
	opRebuild( false );
	opGather();
	opClear();
	opRefit();
	opState();
}

// test_dynamic_tree.c TreeOneProxyTest plus TreeRayCastTest's rays
static void scenarioOne( void )
{
	opTree( 1 );
	b2AABB b = box( -1, -1, 1, 1 );
	int id = opCreate( b, 1, 7, false );
	opState();
	opInfo();
	opProxy( id );
	opQuery( false, box( 0.4f, 0.4f, 0.6f, 0.6f ), ALL, -1 );
	opQuery( false, box( 5, 5, 6, 6 ), ALL, -1 );
	opQuery( false, box( 0.4f, 0.4f, 0.6f, 0.6f ), 2, -1 );
	opQuery( true, box( 0.4f, 0.4f, 0.6f, 0.6f ), 2, -1 );
	opQuery( false, box( 1, 1, 2, 2 ), ALL, -1 ); // touching corner
	float rays[][4] = {
		{ -3, 0, 6, 0 },   { 3, 0, -6, 0 },	 { 0, -3, 0, 6 },  { 0, 3, 0, -6 }, { -3, 2, 6, 0 }, { 2, -3, 0, 6 },
		{ 0, 0, 2, 0 },	   { -2, -2, 4, 4 }, { -2, 1.5f, 4, 0 }, { -2, 1, 4, 0 }, { -3, 0, 0.5f, 0 }, { 0, 0, 0, 0 },
		{ -2, 0, 1, 0 },   { -1, 5, 3, 0 },
	};
	for ( int i = 0; i < (int)( sizeof( rays ) / sizeof( rays[0] ) ); ++i )
	{
		for ( int mode = 0; mode < 3; ++mode )
		{
			opRay( (b2Vec2){ rays[i][0], rays[i][1] }, (b2Vec2){ rays[i][2], rays[i][3] }, 1.0f, ALL, mode );
		}
	}
	opRay( (b2Vec2){ -3, 0 }, (b2Vec2){ 6, 0 }, 0.25f, ALL, 0 ); // short max fraction
	opRay( (b2Vec2){ -3, 0 }, (b2Vec2){ 6, 0 }, 1.0f, 2, 0 ); // filtered
	opBoxCast( box( -3, 0.25f, -2, 0.75f ), (b2Vec2){ 10, 0 }, 1.0f, ALL, 0 );
	opBoxCast( box( -3, 5, -2, 6 ), (b2Vec2){ 10, 0 }, 1.0f, ALL, 0 );
	opBoxCast( box( -0.5f, -0.5f, 0.5f, 0.5f ), (b2Vec2){ 0, 0 }, 1.0f, ALL, 1 ); // inside, no motion
	opRebuild( true );
	opState();
	b2AABB enlarged = grow( b, 0.5f );
	opMark( id, enlarged );
	opInfo();
	opRefit();
	opInfo();
	opRebuild( false );
	opInfo();
	opMarkSerial( id );
	opGather();
	opClear();
	opInfo();
	opEnlarge( id, grow( enlarged, 0.25f ) );
	opState();
	opDestroy( id );
	opState();
	opInfo();
	opQuery( false, box( -10, -10, 10, 10 ), ALL, -1 );

	// TreeRayCastTest's second box
	opTree( 16 );
	opCreate( b, 1, 0, false );
	opCreate( box( 10, 4, 11, 6 ), 1, 1, false );
	opState();
	float rays2[][4] = { { 0, 5, 21, 0 }, { 10.5f, 0, 0, 21 }, { 0, 7, 21, 0 }, { 12, 0, 0, 21 } };
	for ( int i = 0; i < 4; ++i )
	{
		opRay( (b2Vec2){ rays2[i][0], rays2[i][1] }, (b2Vec2){ rays2[i][2], rays2[i][3] }, 1.0f, ALL, 0 );
	}
}

// TreeLeafRootTest
static void scenarioLeafRoot( void )
{
	opTree( 16 );
	b2AABB all = box( -1, -1, 40, 2 );
	int a = opCreate( box( 0, 0, 1, 1 ), 1, 0, false );
	int b = opCreate( box( 10, 0, 11, 1 ), 1, 1, false );
	opState();
	opDestroy( a );
	opState();
	opQuery( false, all, ALL, -1 );
	int c = opCreate( box( 20, 0, 21, 1 ), 1, 2, false );
	opState();
	int d = opCreate( box( 30, 0, 31, 1 ), 1, 3, false );
	opState();
	opQuery( false, all, ALL, -1 );
	opDestroy( b );
	opState();
	opRebuild( true );
	opState();
	opDestroy( c );
	opState();
	opDestroy( d );
	opState();
	opInfo();
}

// Random creates, moves, destroys, enlarges with mixed categories, then builds
static void scenarioRandom( void )
{
	opTree( 16 );
	int ids[400];
	bool live[400] = { 0 };
	int count = 0;
	uint64_t cats[3] = { 1, 2, 4 };
	for ( int i = 0; i < 200; ++i )
	{
		ids[count] = opCreate( randBox( 50, 0.25f, 2 ), cats[grand() % 3], (uint64_t)i | ( (uint64_t)( i & 3 ) << 40 ), false );
		live[count] = true;
		count += 1;
	}
	opState();
	opInfo();
	probe( 12, 50, ALL );
	probe( 6, 50, 2 );
	probe( 4, 50, 5 );
	opQuery( false, box( -60, -60, 60, 60 ), ALL, 5 ); // stop early
	opQuery( true, box( -60, -60, 60, 60 ), ALL, 17 );
	opQuery( false, box( -60, -60, 60, 60 ), 0, -1 ); // mask filters everything

	for ( int step = 0; step < 240; ++step )
	{
		int i = (int)( grand() % (uint32_t)count );
		uint32_t what = grand() % 10;
		if ( live[i] == false )
		{
			if ( what < 5 )
			{
				ids[i] = opCreate( randBox( 50, 0.25f, 2 ), cats[grand() % 3], 1000u + (uint64_t)step, false );
				live[i] = true;
			}
			continue;
		}

		if ( what < 4 )
		{
			opMove( ids[i], randBox( 50, 0.25f, 2 ), false );
		}
		else if ( what < 6 )
		{
			opDestroy( ids[i] );
			live[i] = false;
		}
		else if ( what < 7 )
		{
			b2AABB fat = grow( b2DynamicTree_GetProxyBounds( T, ids[i] ), 0.5f );
			opEnlarge( ids[i], fat );
		}
		else if ( what < 8 )
		{
			opSetCat( ids[i], cats[grand() % 3] );
		}
		else
		{
			ids[count] = opCreate( randBox( 50, 0.25f, 2 ), cats[grand() % 3], 2000u + (uint64_t)step, false );
			live[count] = true;
			count += 1;
		}

		if ( step % 60 == 59 )
		{
			opState();
			opInfo();
			probe( 3, 50, ALL );
		}
	}

	opGather();
	opRebuild( false );
	opState();
	opInfo();
	probe( 6, 50, ALL );

	// Partial marks, refit on the ordered tree, partial rebuild
	for ( int i = 0; i < count; i += 3 )
	{
		if ( live[i] )
		{
			opMark( ids[i], grow( b2DynamicTree_GetProxyBounds( T, ids[i] ), 0.5f ) );
		}
	}
	opGather();
	opRefit();
	opState();
	probe( 4, 50, ALL );
	opRebuild( false );
	opState();
	opInfo();

	// Moves with marks, serial marks, partial rebuild of an unordered tree
	for ( int i = 1; i < count; i += 7 )
	{
		if ( live[i] )
		{
			opMove( ids[i], randBox( 50, 0.25f, 2 ), true );
		}
	}
	for ( int i = 2; i < count; i += 11 )
	{
		if ( live[i] )
		{
			opMarkSerial( ids[i] );
		}
	}
	opInfo();
	opRefit();
	opRebuild( false );
	opState();
	opRebuild( true );
	opState();
	opInfo();
	probe( 6, 50, ALL );
}

// Many identical boxes: every cost ties
static void scenarioIdentical( void )
{
	opTree( 16 );
	for ( int i = 0; i < 40; ++i )
	{
		opCreate( box( -1, -1, 1, 1 ), 1, (uint64_t)i, false );
	}
	opState();
	opInfo();
	opQuery( false, box( 0, 0, 0, 0 ), ALL, -1 );
	opRay( (b2Vec2){ -5, 0 }, (b2Vec2){ 10, 0 }, 1.0f, ALL, 0 );
	opRay( (b2Vec2){ -5, 0 }, (b2Vec2){ 10, 0 }, 1.0f, ALL, 1 );
	opBoxCast( box( -6, -0.5f, -5, 0.5f ), (b2Vec2){ 10, 0 }, 1.0f, ALL, 4 );
	opRebuild( true );
	opState();
	opQuery( false, box( 0, 0, 0, 0 ), ALL, -1 );
	// identical centres, different sizes
	for ( int i = 0; i < 20; ++i )
	{
		float s = 1.0f + 0.5f * (float)i;
		opCreate( box( -s, -s, s, s ), 2, 100u + (uint64_t)i, false );
	}
	opState();
	opRebuild( true );
	opState();
	opInfo();
}

// Deep and unbalanced trees
static void scenarioDeep( void )
{
	// A sorted row
	opTree( 16 );
	for ( int i = 0; i < 100; ++i )
	{
		float x = (float)i;
		opCreate( box( x, 0, x + 1, 1 ), 1, (uint64_t)i, false );
	}
	opState();
	opInfo();
	probe( 3, 50, ALL );

	// Nested boxes, each containing all before it: a chain of depth n
	opTree( 16 );
	for ( int i = 0; i < 300; ++i )
	{
		float s = 1.0f + (float)i;
		opCreate( box( -s, -s, s, s ), 1, (uint64_t)i, false );
	}
	opInfo();
	opQuery( false, box( 0, 0, 0.5f, 0.5f ), ALL, 10 );
	opRay( (b2Vec2){ -400, 0.5f }, (b2Vec2){ 800, 0 }, 1.0f, ALL, 4 );
	opBoxCast( box( -400, 0, -399, 1 ), (b2Vec2){ 800, 0 }, 1.0f, ALL, 3 );
	opRebuild( false ); // unordered, nothing marked: copies the chain
	opState();
	opRebuild( true );
	opInfo();

	// Moves without rotation into a corner
	opTree( 16 );
	int ids[64];
	for ( int i = 0; i < 64; ++i )
	{
		ids[i] = opCreate( randBox( 20, 0.5f, 1 ), 1, (uint64_t)i, false );
	}
	for ( int i = 0; i < 64; ++i )
	{
		float s = (float)i * 0.25f;
		opMove( ids[i], box( 100 + s, 100 + s, 101 + s, 101 + s ), false );
	}
	opState();
	opInfo();
	probe( 3, 120, ALL );
}

// test_dynamic_tree.c TreeGridMovementTest
static void scenarioGrid( void )
{
	opTree( 16 );
	int ids[400];
	int n = 0;
	for ( int i = 0; i < 20; ++i )
	{
		for ( int j = 0; j < 20; ++j )
		{
			ids[n] = opCreate( box( (float)i, (float)j, (float)i + 1, (float)j + 1 ), 1, (uint64_t)i, false );
			n += 1;
		}
	}
	opInfo();
	for ( int k = 0; k < n; ++k )
	{
		b2AABB a = b2DynamicTree_GetProxyBounds( T, ids[k] );
		opMove( ids[k], box( a.lowerBound.x + 10, a.lowerBound.y + 20, a.upperBound.x + 10, a.upperBound.y + 20 ), false );
	}
	opInfo();
	opRebuild( true );
	opState();
	opInfo();
	probe( 4, 25, ALL );
}

// test_dynamic_tree.c TreeDfsOrderTest and TreeStaleAfterInsertRemoveTest
static void scenarioOrder( void )
{
	opTree( 200 );
	int ids[64];
	int n = 50;
	for ( int i = 0; i < n; ++i ) ids[i] = opCreate( randBox( 50, 0.25f, 2 ), 1, (uint64_t)i, false );
	opRebuild( true );
	ids[n] = opCreate( randBox( 50, 0.25f, 2 ), 1, (uint64_t)n, false );
	n += 1;
	opInfo();
	opRebuild( true );
	opMove( ids[7], randBox( 50, 0.25f, 2 ), false );
	opInfo();
	opRebuild( true );
	opDestroy( ids[3] );
	opDestroy( ids[20] );
	ids[3] = ids[n - 1];
	ids[20] = ids[n - 2];
	n -= 2;
	opState();
	opMark( ids[10], grow( b2DynamicTree_GetProxyBounds( T, ids[10] ), 0.5f ) );
	opRefit();
	opState();
	opRebuild( false );
	opState();
	ids[n] = opCreate( box( -100, -100, 100, 100 ), 1, (uint64_t)n, false );
	n += 1;
	opInfo();
	opState();
	opMark( ids[10], grow( b2DynamicTree_GetProxyBounds( T, ids[10] ), 0.5f ) );
	opRefit(); // descent on an unordered tree
	opState();
	opClear();
	opInfo();
	opRebuild( false );
	opState();

	opTree( 16 );
	int s[16];
	for ( int i = 0; i < 16; ++i ) s[i] = opCreate( box( 2.0f * i, 0, 2.0f * i + 1, 1 ), 1, (uint64_t)i, true );
	opState();
	opRebuild( false );
	opMark( s[0], box( 0, 0, 40, 40 ) );
	opRefit();
	opInfo();
	opRebuild( false );
	int extra = opCreate( box( 100, 100, 101, 101 ), 1, 99, true );
	opDestroy( extra );
	opInfo();
	opRebuild( false );
	opMark( s[0], box( -10, -10, 60, 60 ) );
	opRefit();
	opState();
	opInfo();
}

// Proxy pool growth beyond the initial capacity, user data above 32 bits,
// enlarge chains, and destroy everything
static void scenarioPool( void )
{
	opTree( 16 );
	int ids[100];
	for ( int i = 0; i < 100; ++i )
	{
		uint64_t user = ( i % 5 == 0 ) ? UINT64_MAX - (uint64_t)i : ( (uint64_t)0x80000000u + (uint64_t)i );
		ids[i] = opCreate( randBox( 30, 0.25f, 1 ), (uint64_t)1 << ( i % 64 ), user, i % 4 == 0 );
	}
	opState();
	opGather();
	opQuery( false, box( -30, -30, 30, 30 ), 0x5555555555555555ull, -1 );
	opQuery( false, box( -30, -30, 30, 30 ), (uint64_t)1 << 63, -1 );
	for ( int i = 0; i < 100; i += 9 )
	{
		opEnlarge( ids[i], grow( b2DynamicTree_GetProxyBounds( T, ids[i] ), 2 ) );
	}
	opState();
	opRebuild( false );
	opState();
	for ( int i = 0; i < 100; ++i )
	{
		opDestroy( ids[( i * 37 ) % 100] );
		if ( i % 25 == 24 ) opState();
	}
	opInfo();
	for ( int i = 0; i < 30; ++i ) opCreate( randBox( 30, 0.25f, 1 ), 1, (uint64_t)i, false );
	opState();
}

// Zero-size root, rebuild early out, and an unordered tree shrunk to a leaf root
static void scenarioEdge( void )
{
	opTree( 16 );
	int a = opCreate( box( 1, 1, 1, 1 ), 1, 0, false );
	int b = opCreate( box( 1, 1, 1, 1 ), 1, 1, false );
	opInfo();
	opQuery( false, box( 1, 1, 1, 1 ), ALL, -1 );
	opRay( (b2Vec2){ 0, 1 }, (b2Vec2){ 2, 0 }, 1.0f, ALL, 0 );
	opRebuild( true );
	opRebuild( false );
	opDestroy( a );
	opDestroy( b );
	opState();

	int ids[8];
	for ( int i = 0; i < 8; ++i ) ids[i] = opCreate( box( 2.0f * i, 0, 2.0f * i + 1, 1 ), 1, (uint64_t)i, false );
	int big = opCreate( box( -100, -100, 100, 100 ), 1, 8, false );
	opInfo();
	for ( int i = 0; i < 8; ++i ) opDestroy( ids[i] );
	opState();
	opInfo();
	opMark( big, box( -101, -100, 100, 100 ) );
	opRefit();
	opState();
	opRebuild( false );
	opState();
}

int main( void )
{
	scenarioEmpty();
	scenarioOne();
	scenarioLeafRoot();
	scenarioRandom();
	scenarioIdentical();
	scenarioDeep();
	scenarioGrid();
	scenarioOrder();
	scenarioPool();
	scenarioEdge();
	b2DestroyDynamicTree( T );
	return 0;
}
