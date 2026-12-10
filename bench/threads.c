// Pyramid benchmark across worker counts (C side of bench/threads.lisp).
//   threads BASE STEPS SLEEP MODE WORKERS...
// MODE builtin: box2d's own scheduler (workerCount > 1, no task callbacks), the
//               scheduler loom-box2d ports.
// MODE pool:    the small pthread task system below, plugged in through
//               enqueueTask / finishTask.
// Env LOOM_SSE2=1 forces the 4-wide solver (b2World_EnableSSE2Fallback).
// Best of 5 trials (env LOOM_TRIALS), microseconds per step after a first
// step; the checksum (FNV-1a over every body's position and rotation bits) is
// comparable with the Lisp one.
#include "box2d/box2d.h"
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now( void )
{
	struct timespec t;
	clock_gettime( CLOCK_MONOTONIC, &t );
	return t.tv_sec + 1e-9 * t.tv_nsec;
}

// ---------------------------------------------------------------- task pool
// A fixed array of task slots filled by enqueue. Workers claim a pending slot
// with a CAS and run it; idle workers sleep on a condition variable. finish
// runs pending tasks while it waits for its own.

enum { POOL_MAX_TASKS = 256, POOL_MAX_THREADS = 32 };
enum { SLOT_FREE, SLOT_PENDING, SLOT_CLAIMED, SLOT_DONE };

typedef struct PoolTask
{
	b2TaskCallbackFcn* fcn;
	void* context;
	_Atomic int status;
} PoolTask;

typedef struct Pool
{
	PoolTask tasks[POOL_MAX_TASKS];
	_Atomic int count;
	_Atomic int shutdown;
	pthread_mutex_t mutex;
	pthread_cond_t wake;
	int sleeping;
	pthread_t threads[POOL_MAX_THREADS];
	int threadCount;
} Pool;

static int PoolRunOne( Pool* pool )
{
	int n = atomic_load( &pool->count );
	for ( int i = 0; i < n; ++i )
	{
		PoolTask* t = pool->tasks + i;
		int expected = SLOT_PENDING;
		if ( atomic_load( &t->status ) == SLOT_PENDING &&
			 atomic_compare_exchange_strong( &t->status, &expected, SLOT_CLAIMED ) )
		{
			t->fcn( t->context );
			atomic_store( &t->status, SLOT_DONE );
			return 1;
		}
	}
	return 0;
}

static void* PoolWorker( void* arg )
{
	Pool* pool = arg;
	while ( atomic_load( &pool->shutdown ) == 0 )
	{
		if ( PoolRunOne( pool ) )
		{
			continue;
		}
		// spin briefly, then sleep until the next enqueue
		int found = 0;
		double t0 = now();
		while ( now() - t0 < 50e-6 )
		{
			if ( PoolRunOne( pool ) )
			{
				found = 1;
				break;
			}
			__builtin_ia32_pause();
		}
		if ( found )
		{
			continue;
		}
		// Recheck under the mutex: enqueue publishes a task before it takes the
		// mutex to signal, and stop sets the flag under it, so neither wake-up
		// can be lost between this check and the wait.
		pthread_mutex_lock( &pool->mutex );
		int pending = atomic_load( &pool->shutdown ) != 0;
		int n = atomic_load( &pool->count );
		for ( int i = 0; i < n && pending == 0; ++i )
		{
			pending = atomic_load( &pool->tasks[i].status ) == SLOT_PENDING;
		}
		if ( pending == 0 )
		{
			pool->sleeping += 1;
			pthread_cond_wait( &pool->wake, &pool->mutex );
			pool->sleeping -= 1;
		}
		pthread_mutex_unlock( &pool->mutex );
	}
	return NULL;
}

static void* PoolEnqueue( b2TaskCallbackFcn* fcn, void* context, void* userContext )
{
	Pool* pool = userContext;
	int slot = atomic_load( &pool->count );
	PoolTask* t = pool->tasks + slot;
	t->fcn = fcn;
	t->context = context;
	atomic_store( &t->status, SLOT_PENDING );
	atomic_store( &pool->count, slot + 1 );
	pthread_mutex_lock( &pool->mutex );
	if ( pool->sleeping > 0 )
	{
		pthread_cond_signal( &pool->wake );
	}
	pthread_mutex_unlock( &pool->mutex );
	return t;
}

static void PoolFinish( void* userTask, void* userContext )
{
	Pool* pool = userContext;
	PoolTask* t = userTask;
	while ( atomic_load( &t->status ) != SLOT_DONE )
	{
		if ( PoolRunOne( pool ) == 0 )
		{
			__builtin_ia32_pause();
		}
	}
}

static void PoolStart( Pool* pool, int workers )
{
	memset( pool, 0, sizeof( *pool ) );
	pthread_mutex_init( &pool->mutex, NULL );
	pthread_cond_init( &pool->wake, NULL );
	pool->threadCount = workers - 1;
	for ( int i = 0; i < pool->threadCount; ++i )
	{
		pthread_create( pool->threads + i, NULL, PoolWorker, pool );
	}
}

static void PoolStop( Pool* pool )
{
	pthread_mutex_lock( &pool->mutex );
	atomic_store( &pool->shutdown, 1 );
	pthread_cond_broadcast( &pool->wake );
	pthread_mutex_unlock( &pool->mutex );
	for ( int i = 0; i < pool->threadCount; ++i )
	{
		pthread_join( pool->threads[i], NULL );
	}
}

// ---------------------------------------------------------------- benchmark

static uint64_t Mix( uint64_t h, uint64_t bits )
{
	return ( h ^ bits ) * 0x100000001b3ull;
}

int main( int argc, char** argv )
{
	if ( argc < 6 )
	{
		fprintf( stderr, "usage: threads BASE STEPS SLEEP builtin|pool WORKERS...\n" );
		return 1;
	}
	int base = atoi( argv[1] ), steps = atoi( argv[2] ), sleep = atoi( argv[3] );
	int pool = strcmp( argv[4], "pool" ) == 0;
	int trials = getenv( "LOOM_TRIALS" ) ? atoi( getenv( "LOOM_TRIALS" ) ) : 5;
	int sse2 = getenv( "LOOM_SSE2" ) != NULL && atoi( getenv( "LOOM_SSE2" ) ) != 0;
	int bodyCapacity = base * ( base + 1 ) / 2;
	b2BodyId* bodies = malloc( sizeof( b2BodyId ) * bodyCapacity );

	for ( int a = 5; a < argc; ++a )
	{
		int workers = atoi( argv[a] );
		double best = 1e9;
		uint64_t sum = 0;
		int awake = 0;
		for ( int trial = 0; trial < trials; ++trial )
		{
			Pool p;
			b2WorldDef wd = b2DefaultWorldDef();
			wd.workerCount = workers;
			wd.enableSleep = sleep != 0;
			if ( pool )
			{
				PoolStart( &p, workers );
				wd.enqueueTask = PoolEnqueue;
				wd.finishTask = PoolFinish;
				wd.userTaskContext = &p;
			}
			b2WorldId w = b2CreateWorld( &wd );
			b2World_EnableSSE2Fallback( w, sse2 );
			b2BodyDef bd = b2DefaultBodyDef();
			bd.position = ( b2Pos ){ 0.0, -1.0 };
			b2ShapeDef sd = b2DefaultShapeDef();
			b2Polygon gp = b2MakeBox( 200.0f, 1.0f );
			b2CreatePolygonShape( b2CreateBody( w, &bd ), &sd, &gp );
			b2Polygon box = b2MakeBox( 0.5f, 0.5f );
			int n = 0;
			for ( int i = 0; i < base; ++i )
				for ( int j = i; j < base; ++j )
				{
					b2BodyDef d = b2DefaultBodyDef();
					d.type = b2_dynamicBody;
					d.position = ( b2Pos ){ (double)( (float)( j - i ) * 1.0f + (float)i * 0.5f - (float)base * 0.5f ),
											 (double)( 0.5f + (float)i * 1.0f ) };
					bodies[n] = b2CreateBody( w, &d );
					b2CreatePolygonShape( bodies[n], &sd, &box );
					n += 1;
				}

			if ( pool )
			{
				atomic_store( &p.count, 0 );
			}
			b2World_Step( w, 1.0f / 60.0f, 4 );
			double t0 = now();
			for ( int s = 1; s < steps; ++s )
			{
				if ( pool )
				{
					// all tasks of the previous step are finished
					atomic_store( &p.count, 0 );
				}
				b2World_Step( w, 1.0f / 60.0f, 4 );
			}
			double dt = ( now() - t0 ) / ( steps - 1 );
			if ( dt < best )
				best = dt;

			uint64_t h = 0xcbf29ce484222325ull;
			for ( int i = 0; i < n; ++i )
			{
				b2Pos pos = b2Body_GetPosition( bodies[i] );
				b2Rot rot = b2Body_GetRotation( bodies[i] );
				uint64_t x, y;
				uint32_t c, s;
				memcpy( &x, &pos.x, 8 );
				memcpy( &y, &pos.y, 8 );
				memcpy( &c, &rot.c, 4 );
				memcpy( &s, &rot.s, 4 );
				h = Mix( Mix( Mix( Mix( h, x ), y ), c ), s );
			}
			sum = h;
			awake = b2World_GetAwakeBodyCount( w );
			b2DestroyWorld( w );
			if ( pool )
			{
				PoolStop( &p );
			}
		}
		printf( "C %s base %d sleep %d /%d workers %2d: %8.1f us/step  checksum %016llX awake %d\n", pool ? "pool" : "builtin",
				base, sleep, sse2 ? 4 : 8, workers, best * 1e6, (unsigned long long)sum, awake );
		fflush( stdout );
	}
	free( bodies );
	return 0;
}
