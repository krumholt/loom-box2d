// Golden data for src/containers.lisp: id pool, bit set, hash set, key hash.
// Every operation is printed with its arguments and the observable state
// after it, so the Lisp test replays the operations without the generator.
//
//   (key-hash K H)                       b2KeyHash
//   (pair-key A B K)                     B2_SHAPE_PAIR_KEY
//   (set-capacity N CAP)                 b2CreateSet(N) capacity
//   (set-new N)                          start a new hash set with b2CreateSet(N)
//   (add K FOUND COUNT CAP)              b2AddKey
//   (remove K FOUND COUNT)               b2RemoveKey
//   (contains K FOUND)                   b2ContainsKey
//   (contains-hashed K H FOUND)          b2ContainsHashedKey
//   (clear)                              b2ClearSet
//   (items CAP COUNT k0 k1 ...)          the slot layout
//   (pool-new)                           b2CreateIdPool
//   (alloc ID COUNT CAP)                 b2AllocId, then b2GetIdCount, b2GetIdCapacity
//   (free ID COUNT CAP)                  b2FreeId
//   (free-list id0 id1 ...)              the pool's free array
//   (bs-create S BITCAP BLOCKCAP)        bit set S (0 or 1) = b2CreateBitSet(BITCAP)
//   (bs-count-clear S N BLOCKCAP BLOCKCOUNT)
//   (bs-set S I) (bs-clear S I)
//   (bs-set-grow S I BLOCKCAP BLOCKCOUNT)
//   (bs-grow S BLOCKCOUNT BLOCKCAP)
//   (bs-get S I RESULT)
//   (bs-union)                           b2InPlaceUnion(set0, set1)
//   (bs-state S BLOCKCAP BLOCKCOUNT POPCOUNT w0 w1 ... w[BLOCKCAP-1])
//   (bs-iter S i0 i1 ...)                set bits in b2CTZ64 loop order
#include "golden.h"

#include "bitset.h"
#include "id_pool.h"
#include "platform.h"
#include "table.h"

static void gu( uint64_t x ) { printf( " %llu", (unsigned long long)x ); }

static uint64_t grand64( void )
{
	uint64_t hi = grand();
	return hi << 32 | grand();
}

static void print_items( b2HashSet* set )
{
	printf( "(items" );
	gi( set->capacity );
	gi( set->count );
	for ( uint32_t i = 0; i < set->capacity; ++i ) gu( set->items[i].key );
	printf( ")\n" );
}

static void set_op( b2HashSet* set, uint64_t key, uint32_t r )
{
	if ( r < 5 )
	{
		bool found = b2AddKey( set, key );
		printf( "(add" ); gu( key ); gb( found ); gi( set->count ); gi( set->capacity ); printf( ")\n" );
	}
	else if ( r < 8 )
	{
		bool found = b2RemoveKey( set, key );
		printf( "(remove" ); gu( key ); gb( found ); gi( set->count ); printf( ")\n" );
	}
	else if ( r < 9 )
	{
		bool found = b2ContainsKey( set, key );
		printf( "(contains" ); gu( key ); gb( found ); printf( ")\n" );
	}
	else
	{
		uint64_t hash = b2KeyHash( key );
		bool found = b2ContainsHashedKey( set, key, hash );
		printf( "(contains-hashed" ); gu( key ); gu( hash ); gb( found ); printf( ")\n" );
	}
}

static void hash_tests( void )
{
	uint64_t fixed[] = { 0, 1, 2, 3, 42, 0xffffffffull, 0x100000000ull, 0x8000000000000000ull,
						 0xfffffffffffffffeull, 0xffffffffffffffffull, 0x123456789abcdefull };
	for ( int i = 0; i < (int)( sizeof fixed / sizeof fixed[0] ); ++i )
	{
		printf( "(key-hash" ); gu( fixed[i] ); gu( b2KeyHash( fixed[i] ) ); printf( ")\n" );
	}
	for ( int i = 0; i < 40; ++i )
	{
		uint64_t k = grand64();
		printf( "(key-hash" ); gu( k ); gu( b2KeyHash( k ) ); printf( ")\n" );
	}

	int pairs[][2] = { { 5, 10 }, { 10, 5 }, { 3, 3 }, { 0, 1 }, { 1, 0 }, { 0x7fffffff, 0 }, { 0x7ffffffe, 0x7fffffff } };
	for ( int i = 0; i < (int)( sizeof pairs / sizeof pairs[0] ); ++i )
	{
		uint64_t k = B2_SHAPE_PAIR_KEY( pairs[i][0], pairs[i][1] );
		printf( "(pair-key" ); gi( pairs[i][0] ); gi( pairs[i][1] ); gu( k ); printf( ")\n" );
	}
	for ( int i = 0; i < 20; ++i )
	{
		int a = grand() % 100000, b = grand() % 100000;
		uint64_t k = B2_SHAPE_PAIR_KEY( a, b );
		printf( "(pair-key" ); gi( a ); gi( b ); gu( k ); printf( ")\n" );
	}

	int caps[] = { 0, 1, 15, 16, 17, 31, 32, 33, 100, 1000, 1024, 1025 };
	for ( int i = 0; i < (int)( sizeof caps / sizeof caps[0] ); ++i )
	{
		b2HashSet set = b2CreateSet( caps[i] );
		printf( "(set-capacity" ); gi( caps[i] ); gi( set.capacity ); printf( ")\n" );
		b2DestroySet( &set );
	}
}

static void set_tests( void )
{
	// shape-pair keys of 40 shapes, as the broad-phase uses them
	{
		printf( "(set-new 16)\n" );
		b2HashSet set = b2CreateSet( 16 );
		for ( int n = 0; n < 3000; ++n )
		{
			int a = grand() % 40, b = grand() % 40;
			if ( a == b ) b = ( b + 1 ) % 40;
			uint64_t key = B2_SHAPE_PAIR_KEY( a, b );
			// add-heavy first, remove-heavy later
			uint32_t r = grand() % 10;
			if ( n > 2000 && r < 3 ) r = 6;
			set_op( &set, key, r );
			if ( n % 250 == 249 ) print_items( &set );
		}
		print_items( &set );
		printf( "(clear)\n" );
		b2ClearSet( &set );
		print_items( &set );
		for ( int n = 0; n < 20; ++n ) set_op( &set, grand() % 30 + 1, grand() % 10 );
		print_items( &set );
		b2DestroySet( &set );
	}

	// small dense keys in a small table: long probe chains, wrap-around
	{
		printf( "(set-new 1)\n" );
		b2HashSet set = b2CreateSet( 1 );
		for ( int n = 0; n < 2000; ++n )
		{
			uint64_t key = grand() % 48 + 1;
			set_op( &set, key, grand() % 10 );
			if ( n % 100 == 99 ) print_items( &set );
		}
		// remove everything
		for ( uint64_t key = 1; key <= 48; ++key ) set_op( &set, key, 6 );
		print_items( &set );
		b2DestroySet( &set );
	}

	// random 64-bit keys, created with a non power of 2 capacity
	{
		printf( "(set-new 100)\n" );
		b2HashSet set = b2CreateSet( 100 );
		uint64_t keys[64];
		for ( int i = 0; i < 64; ++i ) keys[i] = grand64() | 1;
		for ( int n = 0; n < 1500; ++n )
		{
			set_op( &set, keys[grand() % 64], grand() % 10 );
			if ( n % 300 == 299 ) print_items( &set );
		}
		print_items( &set );
		b2DestroySet( &set );
	}
}

static void pool_tests( void )
{
	printf( "(pool-new)\n" );
	b2IdPool pool = b2CreateIdPool();
	int used[4096];
	int usedCount = 0;
	for ( int n = 0; n < 3000; ++n )
	{
		uint32_t r = grand() % 10;
		bool alloc = usedCount == 0 || ( n < 1000 ? r < 7 : n < 2000 ? r < 4 : r < 5 );
		if ( alloc )
		{
			int id = b2AllocId( &pool );
			used[usedCount++] = id;
			printf( "(alloc" ); gi( id ); gi( b2GetIdCount( &pool ) ); gi( b2GetIdCapacity( &pool ) ); printf( ")\n" );
		}
		else
		{
			int k = grand() % usedCount;
			int id = used[k];
			used[k] = used[--usedCount];
			b2FreeId( &pool, id );
			printf( "(free" ); gi( id ); gi( b2GetIdCount( &pool ) ); gi( b2GetIdCapacity( &pool ) ); printf( ")\n" );
		}
	}
	printf( "(free-list" );
	for ( int i = 0; i < pool.freeArray.count; ++i ) gi( pool.freeArray.data[i] );
	printf( ")\n" );
	b2DestroyIdPool( &pool );
}

static b2BitSet sets[2];

static void bs_state( int s )
{
	b2BitSet* bs = sets + s;
	printf( "(bs-state" ); gi( s ); gi( bs->blockCapacity ); gi( bs->blockCount ); gi( b2CountSetBits( bs ) );
	for ( uint32_t i = 0; i < bs->blockCapacity; ++i ) gu( bs->bits[i] );
	printf( ")\n" );
	printf( "(bs-iter" ); gi( s );
	for ( uint32_t k = 0; k < bs->blockCount; ++k )
	{
		uint64_t word = bs->bits[k];
		while ( word != 0 )
		{
			uint32_t ctz = b2CTZ64( word );
			gi( (int)( 64 * k + ctz ) );
			word = word & ( word - 1 );
		}
	}
	printf( ")\n" );
}

static void bs_count_clear( int s, uint32_t n )
{
	b2SetBitCountAndClear( sets + s, n );
	printf( "(bs-count-clear" ); gi( s ); gi( n ); gi( sets[s].blockCapacity ); gi( sets[s].blockCount ); printf( ")\n" );
}

static void bitset_tests( void )
{
	sets[0] = b2CreateBitSet( 169 );
	printf( "(bs-create 0 169" ); gi( sets[0].blockCapacity ); printf( ")\n" );
	sets[1] = b2CreateBitSet( 10 );
	printf( "(bs-create 1 10" ); gi( sets[1].blockCapacity ); printf( ")\n" );

	// box2d's BitSetTest: Fibonacci bits
	bs_count_clear( 0, 169 );
	int i1 = 0, i2 = 1;
	b2SetBit( sets, i1 );
	printf( "(bs-set 0 0)\n" );
	while ( i2 < 169 )
	{
		b2SetBit( sets, i2 );
		printf( "(bs-set 0" ); gi( i2 ); printf( ")\n" );
		int next = i1 + i2;
		i1 = i2;
		i2 = next;
	}
	for ( int i = 0; i < 200; ++i )
	{
		printf( "(bs-get 0" ); gi( i ); gb( b2GetBit( sets, i ) ); printf( ")\n" );
	}
	bs_state( 0 );

	for ( int round = 0; round < 30; ++round )
	{
		uint32_t n = grand() % 700;
		if ( round == 3 ) n = 0;
		if ( round == 4 ) n = 64;
		if ( round == 5 ) n = 65;
		bs_count_clear( 0, n );
		bs_count_clear( 1, n );
		for ( int m = 0; m < 60; ++m )
		{
			int s = grand() % 2;
			b2BitSet* bs = sets + s;
			uint32_t r = grand() % 10;
			uint32_t limit = bs->blockCount * 64;
			if ( r < 4 && limit > 0 )
			{
				uint32_t i = grand() % limit;
				b2SetBit( bs, i );
				printf( "(bs-set" ); gi( s ); gi( i ); printf( ")\n" );
			}
			else if ( r < 6 )
			{
				uint32_t i = grand() % ( limit + 200 );
				b2ClearBit( bs, i );
				printf( "(bs-clear" ); gi( s ); gi( i ); printf( ")\n" );
			}
			else if ( r < 8 )
			{
				uint32_t i = grand() % ( limit + 200 );
				printf( "(bs-get" ); gi( s ); gi( i ); gb( b2GetBit( bs, i ) ); printf( ")\n" );
			}
			else if ( r < 9 )
			{
				uint32_t i = grand() % ( limit + 300 );
				b2SetBitGrow( bs, i );
				printf( "(bs-set-grow" ); gi( s ); gi( i ); gi( bs->blockCapacity ); gi( bs->blockCount ); printf( ")\n" );
			}
			else
			{
				uint32_t bc = bs->blockCount + 1 + grand() % 4;
				b2GrowBitSet( bs, bc );
				printf( "(bs-grow" ); gi( s ); gi( bc ); gi( bs->blockCapacity ); printf( ")\n" );
			}
		}
		bs_state( 0 );
		bs_state( 1 );
		if ( sets[0].blockCount != sets[1].blockCount )
		{
			bs_count_clear( 1, sets[0].blockCount * 64 );
			for ( int m = 0; m < 10 && sets[1].blockCount > 0; ++m )
			{
				uint32_t i = grand() % ( sets[1].blockCount * 64 );
				b2SetBit( sets + 1, i );
				printf( "(bs-set 1" ); gi( i ); printf( ")\n" );
			}
		}
		{
			b2InPlaceUnion( sets + 0, sets + 1 );
			printf( "(bs-union)\n" );
			bs_state( 0 );
		}
	}

	b2DestroyBitSet( sets + 0 );
	b2DestroyBitSet( sets + 1 );
}

int main( void )
{
	hash_tests();
	set_tests();
	pool_tests();
	bitset_tests();
	return 0;
}
