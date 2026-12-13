/* ============================================================================================
 * TrackIR interoperability data - ISOLATED HERE ON PURPOSE.
 *
 * Everything in this file exists only because games that speak the NaturalPoint "NPClient"
 * interface check for it; none of it is creative work of this project:
 *
 *  - kDllSignature / kAppSignature: the two fixed text blocks a game compares against after
 *    calling NP_GetSignature. They are functional identifiers of the interface.
 *  - npChecksum(): the frame checksum TIR5-era games verify on every NP_GetData frame.
 *  - npObfuscate(): the byte-wise XOR pass ("enhanced" interface) that is applied to a frame with
 *    the 8-byte per-game key the tracker publishes in the shared memory.
 *
 * Provenance: the interface facts (signature text, the checksum's arithmetic, the XOR rule) were
 * taken from the publicly available description in linuxtrack / opentrack's contrib/npclient
 * (which carries no licence grant, so no code was copied from it). The functions below were
 * written for this project from those facts; they must produce bit-identical results, which is
 * what interoperability means here. See ../THIRD-PARTY.md.
 * ============================================================================================ */
#pragma once
#include <stdint.h>

namespace npinterop {

constexpr unsigned kSignatureSize = 200;

inline constexpr char kDllSignature[] =
	"precise head tracking\n put your head into the game\n now go look around\n\n Copyright EyeControl Technologies";
inline constexpr char kAppSignature[] =
	"hardware camera\n software processing data\n track user movement\n\n Copyright EyeControl Technologies";

namespace detail {
inline uint32_t sar(uint32_t v, unsigned n) { return static_cast<uint32_t>(static_cast<int32_t>(v) >> n); }
inline uint32_t s16(const unsigned char* p) {
	return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(static_cast<uint16_t>(p[0] | (p[1] << 8)))));
}
inline uint32_t s8(const unsigned char* p) { return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(*p))); }
} // namespace detail

// Frame checksum. The hash state is a 32-bit word seeded with the length; the input is consumed
// as pairs of sign-extended little-endian 16-bit words. Right shifts are arithmetic.
inline uint32_t npChecksum(const unsigned char* bytes, unsigned size) {
	using namespace detail;
	if (!bytes || size == 0) return 0;
	uint32_t h = size;
	const unsigned char* p = bytes;
	for (unsigned blocks = size / 4; blocks; --blocks, p += 4) {
		h += s16(p);
		const uint32_t mix = (s16(p + 2) ^ (h << 5)) << 11;
		h ^= mix;
		h += sar(h, 11);
	}
	switch (size & 3u) {
	case 3: {
		h += s16(p);
		const uint32_t t = (s8(p + 2) << 2) ^ h;
		h ^= t << 16;
		h += sar(h, 11);
		break;
	}
	case 2:
		h += s16(p);
		h ^= h << 11;
		h += sar(h, 17);
		break;
	case 1:
		h += s8(p);
		h ^= h << 10;
		h += sar(h, 1);
		break;
	default: break;
	}
	h ^= h << 3;
	h += sar(h, 5);
	h ^= h << 4;
	h += sar(h, 17);
	h ^= h << 25;
	h += sar(h, 6);
	return h;
}

// XOR pass over a frame, last byte first, with a rolling one-byte state and the cyclic key.
inline void npObfuscate(unsigned char* bytes, unsigned size, const unsigned char* key, unsigned keySize) {
	if (!bytes || !key || size == 0 || keySize == 0) return;
	unsigned char state = 0x88;
	unsigned k = 0;
	for (unsigned i = size; i-- > 0;) {
		const unsigned char plain = bytes[i];
		bytes[i] = static_cast<unsigned char>(plain ^ key[k] ^ state);
		state = static_cast<unsigned char>(state + i + plain);
		k = (k + 1) % keySize;
	}
}

} // namespace npinterop
