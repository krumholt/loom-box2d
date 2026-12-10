// Helpers for golden-file generators. Output is read by the Lisp reader with
// *read-default-float-format* single-float: floats print with 9 significant
// digits (round-trips binary32), doubles with 17 digits and a d0 exponent.
// Non-finite values print as the symbols +inf -inf nan; READ-GOLDEN gives the symbols.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>

static inline void gf( float x )
{
	if ( isnan( x ) ) printf( " nan" );
	else if ( isinf( x ) ) printf( x > 0 ? " +inf" : " -inf" );
	else printf( " %.9g%s", x, ( x == floorf( x ) && fabsf( x ) < 1e9f ) ? ".0" : "" );
}

static inline void gd( double x )
{
	if ( isnan( x ) ) printf( " nan" );
	else if ( isinf( x ) ) printf( x > 0 ? " +inf" : " -inf" );
	else
	{
		char buf[64];
		snprintf( buf, sizeof buf, "%.17e", x );
		for ( char* p = buf; *p; ++p ) if ( *p == 'e' ) *p = 'd';
		printf( " %s", buf );
	}
}

static inline void gi( long long x ) { printf( " %lld", x ); }
static inline void gb( int x ) { printf( x ? " t" : " nil" ); }

// Deterministic pseudo-random numbers (same generator in every golden program).
static uint32_t g_seed = 12345u;
static inline uint32_t grand( void ) { g_seed = g_seed * 1664525u + 1013904223u; return g_seed; }
// uniform in [lo, hi)
static inline float gfrand( float lo, float hi ) { return lo + ( hi - lo ) * (float)( grand() >> 8 ) / 16777216.0f; }
