// Golden data for src/broad-phase.lisp.
//
// Includes the reference broad_phase.c so its static pair-finding functions can
// be driven directly on a hand-built world (no stack allocator, no task system):
// the driver below does what b2BeginPairs / b2StageSelfPairs / b2EndPairs do,
// minus contact creation, and prints the pair keys found. Every shape is on its
// own body, polygon, default filter, no sensor, no joint, so every candidate
// that is not in the pair set passes b2FlushCandidatePairs' filtering (the Lisp
// test replaces that filtering by "accept all").
//
// Line formats:
//   (key ID TYPE => KEY KTYPE KID)                 proxy key packing
//   (radix (KEY ...) => (SORTED ...))
//   (scene NAME)                                   new world and broad-phase
//   (create TYPE LX LY UX UY CAT SHAPE FORCE => KEY)
//   (move KEY LX LY UX UY) (enlarge KEY LX LY UX UY) (mark KEY) (destroy KEY)
//   (add-pair KEY) (remove-pair KEY)               pair set edits (contacts made / destroyed)
//   (pairs NEED-UPDATE)                            when nothing moved
//   (pairs NEED-UPDATE (SIBLING ...) STATIC-SEED-COUNT ((A B) ...)
//          (CROSS-KEY ...) (ALL-KEY ...) (SORTED-KEY ...))
//      seeds are node index pairs; keys in discovery order after the cross
//      task, after the self task, then radix sorted (contact creation order)
#include "golden.h"

#include "broad_phase.c"

#include <stdlib.h>

static b2World W;
static b2CrossContext CC;
static int g_shapeCount = 0;
static int g_keys[4096];
static b2AABB g_boxes[4096];
static int g_keyCount = 0;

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

static void newScene( const char* name )
{
	if ( W.shapes.data != NULL )
	{
		b2DestroyBroadPhase( &W.broadPhase );
		b2Array_Destroy( W.shapes );
		b2Array_Destroy( W.bodies );
		b2Array_Destroy( W.taskContexts.data[0].pairKeys );
		b2Array_Destroy( W.taskContexts );
	}
	memset( &W, 0, sizeof W );
	b2Capacity capacity = { 0 };
	b2CreateBroadPhase( &W.broadPhase, &capacity );
	W.workerCount = 1;
	b2TaskContext tc = { 0 };
	b2Array_Push( W.taskContexts, tc );
	g_shapeCount = 0;
	g_keyCount = 0;
	printf( "(scene %s)\n", name );
}

static int opCreate( b2BodyType type, b2AABB b, uint64_t cat, bool force )
{
	int shapeId = g_shapeCount++;
	b2Body body = { 0 };
	body.id = shapeId;
	body.type = type;
	body.headJointKey = B2_NULL_INDEX;
	body.jointCount = 0;
	b2Array_Push( W.bodies, body );
	b2Shape shape = { 0 };
	shape.id = shapeId;
	shape.bodyId = shapeId;
	shape.sensorIndex = B2_NULL_INDEX;
	shape.type = b2_polygonShape;
	shape.filter = b2DefaultFilter();
	b2Array_Push( W.shapes, shape );
	int key = b2BroadPhase_CreateProxy( &W.broadPhase, type, b, cat, shapeId, force );
	printf( "(create" ); gi( type ); gbox( b ); gu( cat ); gi( shapeId ); gb( force ); printf( " =>" ); gi( key ); printf( ")\n" );
	g_keys[g_keyCount] = key;
	g_boxes[g_keyCount] = b;
	g_keyCount += 1;
	return key;
}

static void opMove( int k, b2AABB b )
{
	b2BroadPhase_MoveProxy( &W.broadPhase, g_keys[k], b );
	g_boxes[k] = b;
	printf( "(move" ); gi( g_keys[k] ); gbox( b ); printf( ")\n" );
}

static void opEnlarge( int k, float m )
{
	b2AABB a = g_boxes[k];
	b2AABB b = box( a.lowerBound.x - m, a.lowerBound.y - 0.5f * m, a.upperBound.x + 0.25f * m, a.upperBound.y + m );
	b2BroadPhase_MarkProxyMoved( &W.broadPhase, g_keys[k], b );
	g_boxes[k] = b;
	printf( "(enlarge" ); gi( g_keys[k] ); gbox( b ); printf( ")\n" );
}

static void opMark( int k )
{
	b2BroadPhase_MarkProxyMovedSerial( &W.broadPhase, g_keys[k] );
	printf( "(mark" ); gi( g_keys[k] ); printf( ")\n" );
}

static void opDestroy( int k )
{
	b2BroadPhase_DestroyProxy( &W.broadPhase, g_keys[k] );
	printf( "(destroy" ); gi( g_keys[k] ); printf( ")\n" );
	g_keys[k] = g_keys[g_keyCount - 1];
	g_boxes[k] = g_boxes[g_keyCount - 1];
	g_keyCount -= 1;
}

static int sameNode( const b2TreeNode* a, const b2TreeNode* b )
{
	return memcmp( &a->aabb, &b->aabb, sizeof( b2AABB ) ) == 0 && a->flagIndex == b->flagIndex &&
		   a->height == b->height;
}

static int findNode( const b2DynamicTree* tree, const b2TreeNode* node )
{
	int found = -1;
	for ( int n = 0; n < tree->nodeEnd; ++n )
	{
		if ( sameNode( tree->nodes + n, node ) )
		{
			if ( found != -1 ) return -2; // ambiguous
			found = n;
		}
	}
	return found;
}

static void printKeys( const b2Array( uint64_t ) * a )
{
	printf( " (" );
	for ( int i = 0; i < a->count; ++i ) gu( a->data[i] );
	printf( ")" );
}

// b2BeginPairs + b2StageSelfPairs + b2EndPairs without the task system and
// without b2CreateContact; the found keys are added to the pair set (as
// b2CreateContact does).
static void opPairs( void )
{
	b2BroadPhase* bp = &W.broadPhase;
	bool needUpdate = b2HasTreeMoved( bp->trees + b2_staticBody );
	needUpdate = needUpdate || b2NeedsRebuild( bp->trees + b2_kinematicBody );
	needUpdate = needUpdate || b2NeedsRebuild( bp->trees + b2_dynamicBody );
	printf( "(pairs" ); gb( needUpdate );
	if ( needUpdate == false )
	{
		printf( ")\n" );
		return;
	}

	b2Array_Clear( W.taskContexts.data[0].pairKeys );
	const b2DynamicTree* dynamicTree = bp->trees + b2_dynamicBody;
	int pairCapacity = dynamicTree->nodeEnd / 2;
	bp->movedSiblings = malloc( ( pairCapacity + 1 ) * sizeof( int ) );
	int dynamicMoveCount = b2GatherMovedSiblings( dynamicTree, bp->movedSiblings );
	bp->crossContext = &CC;
	int staticSeedCount = b2GatherCrossSeeds( dynamicTree, bp->trees + b2_staticBody, CC.seeds );
	int kinematicSeedCount = b2GatherCrossSeeds( dynamicTree, bp->trees + b2_kinematicBody, CC.seeds + staticSeedCount );
	CC.world = &W;
	CC.staticSeedCount = staticSeedCount;
	CC.crossMoveCount = staticSeedCount + kinematicSeedCount;
	CC.dynamicMoveCount = dynamicMoveCount;

	printf( " (" );
	for ( int i = 0; i < dynamicMoveCount; ++i ) gi( bp->movedSiblings[i] );
	printf( ")" );
	gi( staticSeedCount );
	printf( " (" );
	for ( int i = 0; i < CC.crossMoveCount; ++i )
	{
		// The seeds are node copies; recover their indices from the live nodes.
		const b2DynamicTree* treeB = bp->trees + ( i < staticSeedCount ? b2_staticBody : b2_kinematicBody );
		printf( " (" ); gi( findNode( dynamicTree, &CC.seeds[i].a ) ); gi( findNode( treeB, &CC.seeds[i].b ) ); printf( ")" );
	}
	printf( ")" );

	if ( CC.crossMoveCount > 0 )
	{
		b2CrossPairsTask( 0, CC.crossMoveCount, 0, &CC );
	}
	printKeys( &W.taskContexts.data[0].pairKeys );

	if ( dynamicMoveCount > 0 )
	{
		b2SelfPairsTask( 0, dynamicMoveCount, 0, &W );
	}
	printKeys( &W.taskContexts.data[0].pairKeys );

	// b2EndPairs
	bp->crossContext = NULL;
	b2DynamicTree_ClearMoved( bp->trees + b2_staticBody );
	b2UpdateTreesTask( &W );
	int pairCount = W.taskContexts.data[0].pairKeys.count;
	uint64_t* keys = malloc( ( pairCount + 1 ) * sizeof( uint64_t ) );
	uint64_t* temp = malloc( ( pairCount + 1 ) * sizeof( uint64_t ) );
	memcpy( keys, W.taskContexts.data[0].pairKeys.data, pairCount * sizeof( uint64_t ) );
	if ( pairCount > 1 )
	{
		b2RadixSortKeys( keys, temp, pairCount );
	}
	printf( " (" );
	for ( int i = 0; i < pairCount; ++i ) gu( keys[i] );
	printf( "))\n" );
	for ( int i = 0; i < pairCount; ++i )
	{
		b2AddKey( &bp->pairSet, keys[i] );
		printf( "(add-pair" ); gu( keys[i] ); printf( ")\n" );
	}
	free( keys );
	free( temp );
	free( bp->movedSiblings );
	bp->movedSiblings = NULL;
}

// Destroy some contacts: remove every STRIDE-th key of the pair set (in slot order).
static void removeSomePairs( int stride )
{
	b2HashSet* set = &W.broadPhase.pairSet;
	uint64_t* keys = malloc( ( set->capacity + 1 ) * sizeof( uint64_t ) );
	int n = 0;
	for ( uint32_t i = 0; i < set->capacity; ++i )
	{
		if ( set->items[i].key != 0 ) keys[n++] = set->items[i].key;
	}
	for ( int i = stride - 1; i < n; i += stride )
	{
		b2RemoveKey( set, keys[i] );
		printf( "(remove-pair" ); gu( keys[i] ); printf( ")\n" );
	}
	free( keys );
}

static void randomRound( float range, int moves, int enlarges, int marks, int destroys, int creates, float minHalf,
						 float maxHalf )
{
	for ( int i = 0; i < moves && g_keyCount > 0; ++i )
	{
		int k = (int)( grand() % (uint32_t)g_keyCount );
		if ( B2_PROXY_TYPE( g_keys[k] ) == b2_staticBody && ( grand() & 3 ) != 0 ) continue;
		opMove( k, randBox( range, minHalf, maxHalf ) );
	}
	for ( int i = 0; i < enlarges && g_keyCount > 0; ++i )
	{
		int k = (int)( grand() % (uint32_t)g_keyCount );
		if ( B2_PROXY_TYPE( g_keys[k] ) == b2_staticBody ) continue;
		opEnlarge( k, gfrand( 0.1f, 2.0f ) );
	}
	for ( int i = 0; i < marks && g_keyCount > 0; ++i )
	{
		int k = (int)( grand() % (uint32_t)g_keyCount );
		opMark( k );
	}
	for ( int i = 0; i < destroys && g_keyCount > 1; ++i )
	{
		int k = (int)( grand() % (uint32_t)g_keyCount );
		opDestroy( k );
	}
	for ( int i = 0; i < creates; ++i )
	{
		b2BodyType type = (b2BodyType)( grand() % 3 );
		opCreate( type, randBox( range, minHalf, maxHalf ), 1, ( grand() & 7 ) == 0 );
	}
}

int main( void )
{
	// proxy key packing
	for ( int id = 0; id < 6; ++id )
	{
		for ( int type = 0; type < 3; ++type )
		{
			int key = B2_PROXY_KEY( id * 977, type );
			printf( "(key" ); gi( id * 977 ); gi( type ); printf( " =>" ); gi( key ); gi( B2_PROXY_TYPE( key ) );
			gi( B2_PROXY_ID( key ) ); printf( ")\n" );
		}
	}
	{
		int key = B2_PROXY_KEY( ( 1 << 29 ) - 1, 2 );
		printf( "(key" ); gi( ( 1 << 29 ) - 1 ); gi( 2 ); printf( " =>" ); gi( key ); gi( B2_PROXY_TYPE( key ) );
		gi( B2_PROXY_ID( key ) ); printf( ")\n" );
	}

	// radix sort
	for ( int t = 0; t < 6; ++t )
	{
		int n = t == 0 ? 2 : t == 1 ? 7 : 50 * t;
		uint64_t keys[400], temp[400];
		for ( int i = 0; i < n; ++i )
		{
			uint64_t a = grand() % ( t < 3 ? 40u : 5000u );
			uint64_t b = grand() % ( t < 3 ? 40u : 5000u );
			if ( t == 5 && i % 7 == 0 ) a = b = 3; // duplicates
			keys[i] = t == 4 ? ( (uint64_t)grand() << 32 | grand() ) : ( a << 32 | ( a + b + 1 ) );
		}
		printf( "(radix (" );
		for ( int i = 0; i < n; ++i ) gu( keys[i] );
		b2RadixSortKeys( keys, temp, n );
		printf( ") => (" );
		for ( int i = 0; i < n; ++i ) gu( keys[i] );
		printf( "))\n" );
	}

	// Scene 1: tiny, edge cases (empty trees, a dynamic root leaf, static force).
	newScene( "tiny" );
	opPairs();
	opCreate( b2_staticBody, box( -10, -1, 10, 0 ), 1, false );
	opPairs();
	opCreate( b2_dynamicBody, box( -1, -0.5f, 1, 1 ), 1, false );
	opPairs();
	opPairs();
	opCreate( b2_kinematicBody, box( 0.5f, 0.5f, 2, 2 ), 1, false );
	opCreate( b2_staticBody, box( 0.8f, -2, 1.5f, 3 ), 1, true );
	opPairs();
	opMove( 1, box( -1, 0.1f, 1, 1.6f ) );
	opPairs();
	opCreate( b2_dynamicBody, box( -0.5f, -0.5f, 0.5f, 0.5f ), 1, false );
	opCreate( b2_dynamicBody, box( 3, 3, 4, 4 ), 1, false );
	opPairs();
	opMark( 0 );
	opPairs();
	removeSomePairs( 2 );
	opMark( 1 );
	opPairs();

	// Scene 2: many proxies, rounds of random moves / enlarges / marks / destroys / creates
	newScene( "random" );
	for ( int i = 0; i < 120; ++i ) opCreate( b2_staticBody, randBox( 40, 0.2f, 3 ), 1, false );
	for ( int i = 0; i < 12; ++i ) opCreate( b2_kinematicBody, randBox( 40, 0.5f, 2 ), 1, false );
	for ( int i = 0; i < 260; ++i ) opCreate( b2_dynamicBody, randBox( 40, 0.2f, 1.5f ), 1, false );
	opPairs();
	for ( int round = 0; round < 8; ++round )
	{
		randomRound( 40, 60, 40, 10, 8, 10, 0.2f, 1.5f );
		if ( round % 3 == 2 ) removeSomePairs( 3 + round );
		opPairs();
	}
	// a round where only static proxies move (forces the static tree path alone)
	opCreate( b2_staticBody, randBox( 40, 1, 4 ), 1, true );
	opPairs();
	opPairs();

	// Scene 3: dense cluster, overflows the seed queue and deep stacks
	newScene( "dense" );
	for ( int i = 0; i < 300; ++i ) opCreate( b2_staticBody, randBox( 12, 0.2f, 1.0f ), 1, false );
	for ( int i = 0; i < 30; ++i ) opCreate( b2_kinematicBody, randBox( 12, 0.2f, 1.0f ), 1, false );
	for ( int i = 0; i < 500; ++i ) opCreate( b2_dynamicBody, randBox( 12, 0.1f, 0.6f ), 1, false );
	opPairs();
	for ( int round = 0; round < 4; ++round )
	{
		randomRound( 12, 120, 60, 20, 20, 20, 0.1f, 0.6f );
		removeSomePairs( 4 );
		opPairs();
	}
	return 0;
}
