// Differential lockstep harness for clean-sheet mc68882_top (DUT) vs mc68882_ref_top (REF)
// at the MC68030 CPU-space CIR bus boundary (MC68881UM/AD Sections 3, 4, 6, 7).

#include <algorithm>
#include <cfenv>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "Vtb_fpu_lockstep.h"
#include "verilated.h"

namespace {

// CIR byte offsets (MC68881UM/AD Section 7.2)
constexpr uint8_t CIR_RESPONSE  = 0x00;
constexpr uint8_t CIR_CONTROL   = 0x02;
constexpr uint8_t CIR_SAVE      = 0x04;
constexpr uint8_t CIR_RESTORE   = 0x06;
constexpr uint8_t CIR_OPWORD    = 0x08;
constexpr uint8_t CIR_COMMAND   = 0x0A;
constexpr uint8_t CIR_CONDITION = 0x0E;
constexpr uint8_t CIR_OPERAND   = 0x10;
constexpr uint8_t CIR_REGSELECT = 0x14;
constexpr uint8_t CIR_INSTADDR  = 0x18;
constexpr uint8_t CIR_OPADDR    = 0x1C;

// State frame format words (MC68881UM/AD Section 6.4.2)
constexpr uint16_t FMT_NULL      = 0x0000;
constexpr uint16_t FMT_NOT_READY = 0x0100;
constexpr uint16_t FMT_ERR       = 0x0200;
constexpr uint16_t FMT_IDLE_882  = 0x1F38; // 56 bytes = 14 longwords
constexpr uint16_t FMT_BUSY_882  = 0x1FD4; // 212 bytes = 53 longwords

// External operand formats (cmd[12:10])
constexpr int FMT_L    = 0;
constexpr int FMT_S    = 1;
constexpr int FMT_X    = 2;
constexpr int FMT_P    = 3;
constexpr int FMT_W    = 4;
constexpr int FMT_D    = 5;
constexpr int FMT_B    = 6;
constexpr int FMT_PDYN = 7;

// Control register masks (cmd[12:10] for type 4/5)
constexpr int CR_FPCR  = 4;
constexpr int CR_FPSR  = 2;
constexpr int CR_FPIAR = 1;
constexpr int CR_ALL   = 7;

struct Ext80 {
	uint16_t se;
	uint64_t man;
};

static inline Ext80 ld_to_ext80(long double v) {
	uint8_t raw[16] = {};
	std::memcpy(raw, &v, 10);
	Ext80 r{};
	std::memcpy(&r.man, raw, 8);
	std::memcpy(&r.se, raw + 8, 2);
	return r;
}

constexpr Ext80 FP_RESET_NAN = {0x7FFFu, 0xFFFFFFFFFFFFFFFFull};

struct XorShift64 {
	uint64_t s;
	explicit XorShift64(uint64_t seed = 0x68882C4A5A51234ull) : s(seed ? seed : 1ull) {}
	uint64_t next() {
		uint64_t x = s;
		x ^= x << 13;
		x ^= x >> 7;
		x ^= x << 17;
		s = x;
		return x;
	}
	uint32_t u32() { return static_cast<uint32_t>(next()); }
	int range(int lo, int hi) {
		return lo + static_cast<int>(next() % static_cast<uint64_t>(hi - lo + 1));
	}
};

struct ArchState {
	uint32_t fpcr = 0;
	uint32_t fpsr = 0;
	uint32_t fpiar = 0;
	Ext80 fp[8] = {};
};

struct DialogResult {
	bool took_exc = false;
	bool exc_pre = false;
	uint8_t exc_vec = 0;
	bool pc_req = false;
	bool cond_true = false;
	bool ca_released = false;
	std::vector<uint32_t> dut_out;
	std::vector<uint32_t> ref_out;
};

struct SavedFrame {
	uint16_t fmt = 0;
	std::vector<uint32_t> words;
	bool mid_xfer_in = false;
	std::vector<uint32_t> rem_in_words;
	uint8_t rem_in_bytes = 0;
};

static inline void normalize_finite_ext80_val(const Ext80 &x, bool &sign, int32_t &exp_unbiased, uint64_t &man) {
	sign = (x.se & 0x8000u) != 0;
	uint16_t raw_e = x.se & 0x7FFFu;
	man = x.man;
	if (man == 0) {
		exp_unbiased = 0;
		return;
	}
	int32_t base_e = (raw_e == 0) ? -16382 : (static_cast<int32_t>(raw_e) - 16383);
	int lz = __builtin_clzll(man);
	man <<= lz;
	exp_unbiased = base_e - lz;
}

struct BigUInt {
	std::vector<uint64_t> w;

	void trim() {
		while (!w.empty() && w.back() == 0) w.pop_back();
	}
	bool is_zero() const { return w.empty(); }

	static BigUInt from_u64(uint64_t v) {
		BigUInt r;
		if (v) r.w.push_back(v);
		return r;
	}

	int bitlen() const {
		if (w.empty()) return 0;
		return static_cast<int>((w.size() - 1) * 64) + (64 - __builtin_clzll(w.back()));
	}

	bool get_bit(int idx) const {
		if (idx < 0) return false;
		size_t limb = static_cast<size_t>(idx / 64);
		if (limb >= w.size()) return false;
		return ((w[limb] >> (idx % 64)) & 1ull) != 0;
	}

	bool any_bit_below(int idx) const {
		if (idx <= 0 || w.empty()) return false;
		size_t limb = static_cast<size_t>(idx / 64);
		int bit = idx % 64;
		for (size_t i = 0; i < std::min(limb, w.size()); i++) {
			if (w[i] != 0) return true;
		}
		if (limb < w.size() && bit > 0) {
			uint64_t mask = (1ull << bit) - 1ull;
			if (w[limb] & mask) return true;
		}
		return false;
	}

	void shl_inplace(int s) {
		if (s <= 0 || w.empty()) return;
		size_t word_shift = static_cast<size_t>(s / 64);
		int bit_shift = s % 64;
		std::vector<uint64_t> out(w.size() + word_shift + 1, 0);
		if (bit_shift == 0) {
			for (size_t i = 0; i < w.size(); i++) out[i + word_shift] = w[i];
		} else {
			uint64_t carry = 0;
			for (size_t i = 0; i < w.size(); i++) {
				out[i + word_shift] = (w[i] << bit_shift) | carry;
				carry = w[i] >> (64 - bit_shift);
			}
			out[w.size() + word_shift] = carry;
		}
		w.swap(out);
		trim();
	}

	uint64_t shr_u64(int s) const {
		if (s < 0) return 0;
		size_t limb = static_cast<size_t>(s / 64);
		int bit = s % 64;
		if (limb >= w.size()) return 0;
		uint64_t res = w[limb] >> bit;
		if (bit > 0 && limb + 1 < w.size()) {
			res |= w[limb + 1] << (64 - bit);
		}
		return res;
	}

	static int cmp(const BigUInt &a, const BigUInt &b) {
		if (a.w.size() != b.w.size()) return (a.w.size() < b.w.size()) ? -1 : 1;
		for (size_t i = a.w.size(); i > 0; i--) {
			if (a.w[i - 1] != b.w[i - 1]) return (a.w[i - 1] < b.w[i - 1]) ? -1 : 1;
		}
		return 0;
	}

	void sub_inplace(const BigUInt &b) {
		uint64_t borrow = 0;
		for (size_t i = 0; i < w.size(); i++) {
			uint64_t bv = (i < b.w.size()) ? b.w[i] : 0ull;
			__uint128_t sub = static_cast<__uint128_t>(bv) + borrow;
			if (w[i] >= sub) {
				w[i] -= static_cast<uint64_t>(sub);
				borrow = 0;
			} else {
				w[i] = static_cast<uint64_t>((static_cast<__uint128_t>(1) << 64) + w[i] - sub);
				borrow = 1;
			}
		}
		trim();
	}

	static BigUInt mul(const BigUInt &a, const BigUInt &b) {
		if (a.is_zero() || b.is_zero()) return {};
		BigUInt r;
		r.w.assign(a.w.size() + b.w.size(), 0);
		for (size_t i = 0; i < a.w.size(); i++) {
			__uint128_t carry = 0;
			for (size_t j = 0; j < b.w.size(); j++) {
				__uint128_t cur = static_cast<__uint128_t>(a.w[i]) * b.w[j] + r.w[i + j] + carry;
				r.w[i + j] = static_cast<uint64_t>(cur);
				carry = cur >> 64;
			}
			r.w[i + b.w.size()] = static_cast<uint64_t>(carry);
		}
		r.trim();
		return r;
	}

	static BigUInt pow5(uint32_t e) {
		if (e <= 27) {
			uint64_t v = 1;
			for (uint32_t i = 0; i < e; i++) v *= 5ull;
			return from_u64(v);
		}
		BigUInt res = from_u64(1);
		BigUInt base = from_u64(5);
		while (e > 0) {
			if (e & 1u) res = mul(res, base);
			e >>= 1;
			if (e > 0) base = mul(base, base);
		}
		return res;
	}
};

struct PackedExactResult {
	std::vector<uint32_t> words;
	bool inexact = false;
	bool operr = false;
	bool snan = false;
};

static inline uint64_t pow10_u64(int d) {
	uint64_t r = 1;
	for (int i = 0; i < d; i++) r *= 10ull;
	return r;
}

static void build_scaled_ratio(uint64_t man, int32_t exp_unb, int32_t p, BigUInt &num, BigUInt &den) {
	num = BigUInt::from_u64(man);
	den = BigUInt::from_u64(1);
	if (p > 0) {
		den = BigUInt::pow5(static_cast<uint32_t>(p));
	} else if (p < 0) {
		num = BigUInt::mul(num, BigUInt::pow5(static_cast<uint32_t>(-p)));
	}
	int32_t pow2 = exp_unb - 63 - p;
	if (pow2 > 0) {
		num.shl_inplace(pow2);
	} else if (pow2 < 0) {
		den.shl_inplace(-pow2);
	}
}

static int cmp_abs_pow10(uint64_t man, int32_t exp_unb, int32_t e10) {
	BigUInt num, den;
	build_scaled_ratio(man, exp_unb, e10, num, den);
	return BigUInt::cmp(num, den);
}

static void divmod_small_q(BigUInt num, const BigUInt &den, uint64_t &q_out, BigUInt &rem_out) {
	int max_bit = num.bitlen() - den.bitlen();
	uint64_t q = 0;
	if (max_bit >= 0) {
		BigUInt ds = den;
		ds.shl_inplace(max_bit);
		for (int b = max_bit; b >= 0; b--) {
			if (BigUInt::cmp(num, ds) >= 0) {
				num.sub_inplace(ds);
				if (b < 64) q |= (1ull << b);
			}
			if (b > 0) {
				for (size_t i = 0; i < ds.w.size(); i++) {
					ds.w[i] >>= 1;
					if (i + 1 < ds.w.size()) ds.w[i] |= (ds.w[i + 1] << 63);
				}
				ds.trim();
			}
		}
	}
	q_out = q;
	rem_out = std::move(num);
}

static std::vector<uint32_t> pack_bcd_words(bool sign_m, int32_t e10, uint64_t digits17) {
	if (digits17 == 0) {
		return {sign_m ? 0x80000000u : 0u, 0u, 0u};
	}
	uint8_t d[17] = {};
	uint64_t tmp = digits17;
	for (int i = 0; i < 17; i++) {
		d[i] = static_cast<uint8_t>(tmp % 10ull);
		tmp /= 10ull;
	}
	uint64_t frac16bcd = 0;
	for (int i = 15; i >= 0; i--) {
		frac16bcd = (frac16bcd << 4) | static_cast<uint64_t>(d[i]);
	}
	uint32_t s_e = (e10 < 0) ? 1u : 0u;
	uint32_t abs_e = static_cast<uint32_t>(e10 < 0 ? -e10 : e10);
	if (abs_e > 4999u) abs_e = 4999u;
	uint32_t e0 = abs_e % 10u;
	uint32_t e1 = (abs_e / 10u) % 10u;
	uint32_t e2 = (abs_e / 100u) % 10u;
	uint32_t e3 = (abs_e / 1000u) % 10u;
	uint32_t w0 = (sign_m ? 0x80000000u : 0u) |
	              (s_e << 30) |
	              (e2 << 24) | (e1 << 20) | (e0 << 16) |
	              (e3 << 12) |
	              static_cast<uint32_t>(d[16]);
	return {
		w0,
		static_cast<uint32_t>(frac16bcd >> 32),
		static_cast<uint32_t>(frac16bcd & 0xFFFFFFFFu)
	};
}

// Exact MC68881UM/AD §3.6.3 conversion for FMOVE.P FPn, <ea>{#k}
static PackedExactResult compute_exact_fmove_p(const Ext80 &src_val, int k_raw, uint32_t fpcr) {
	bool sign = (src_val.se & 0x8000u) != 0;
	uint16_t raw_e = src_val.se & 0x7FFFu;
	int k = static_cast<int>(static_cast<int8_t>((k_raw & 0x7F) << 1) >> 1);
	int rnd = (fpcr >> 4) & 3;

	if (raw_e == 0x7FFFu && (src_val.man & 0x7FFFFFFFFFFFFFFFull) != 0) {
		bool snan = (src_val.man & 0x4000000000000000ull) == 0;
		uint32_t w0 = (sign ? 0x80000000u : 0u) | 0x7FFF0000u;
		uint32_t w1 = 0x40000000u | static_cast<uint32_t>((src_val.man >> 32) & 0x3FFFFFFFu);
		uint32_t w2 = static_cast<uint32_t>(src_val.man & 0xFFFFFFFFu);
		return {{w0, w1, w2}, false, false, snan};
	}
	if (k > 17) {
		return {{0x7FFF0000u, 0xFFFFFFFFu, 0xFFFFFFFFu}, false, true, false};
	}
	if (raw_e == 0x7FFFu) {
		return {{(sign ? 0x80000000u : 0u) | 0x7FFF0000u, 0u, 0u}, false, false, false};
	}
	if (src_val.man == 0) {
		return {{sign ? 0x80000000u : 0u, 0u, 0u}, false, false, false};
	}

	int32_t exp_unb = 0;
	uint64_t man = 0;
	bool sign_tmp = false;
	normalize_finite_ext80_val(src_val, sign_tmp, exp_unb, man);

	if (k <= 0) {
		if (exp_unb > 56) {
			return {{0x7FFF0000u, 0xFFFFFFFFu, 0xFFFFFFFFu}, false, true, false};
		}
		BigUInt num = BigUInt::mul(BigUInt::from_u64(man), BigUInt::pow5(static_cast<uint32_t>(-k)));
		int32_t pow2 = exp_unb - 63 - k;
		uint64_t q = 0;
		bool inexact = false;
		if (pow2 >= 0) {
			if (num.bitlen() + pow2 > 57) {
				return {{0x7FFF0000u, 0xFFFFFFFFu, 0xFFFFFFFFu}, false, true, false};
			}
			num.shl_inplace(pow2);
			q = num.w.empty() ? 0ull : num.w[0];
		} else {
			int shift = -pow2;
			if (num.bitlen() - shift > 57) {
				return {{0x7FFF0000u, 0xFFFFFFFFu, 0xFFFFFFFFu}, false, true, false};
			}
			q = num.shr_u64(shift);
			bool rem_nz = num.any_bit_below(shift);
			inexact = rem_nz;
			bool half_bit = num.get_bit(shift - 1);
			bool sticky = num.any_bit_below(shift - 1);
			bool inc = false;
			if (rnd == 0) inc = half_bit && (sticky || ((q & 1ull) != 0));
			else if (rnd == 1) inc = false;
			else if (rnd == 2) inc = sign && rem_nz;
			else inc = !sign && rem_nz;
			if (inc) q += 1ull;
		}
		if (q >= 100000000000000000ull) {
			return {{0x7FFF0000u, 0xFFFFFFFFu, 0xFFFFFFFFu}, false, true, false};
		}
		if (q == 0) {
			return {{sign ? 0x80000000u : 0u, 0u, 0u}, inexact, false, false};
		}
		int ndig = 1;
		uint64_t lim = 10ull;
		while (ndig < 17 && q >= lim) {
			ndig++;
			lim *= 10ull;
		}
		int32_t e10 = (ndig - 1) + k;
		uint64_t digits17 = q * pow10_u64(17 - ndig);
		return {pack_bcd_words(sign, e10, digits17), inexact, false, false};
	}

	double log10_x = static_cast<double>(exp_unb) * 0.30102999566398119521 +
	                 std::log10(static_cast<double>(man) / 9223372036854775808.0);
	int32_t e10 = static_cast<int32_t>(std::floor(log10_x));
	while (cmp_abs_pow10(man, exp_unb, e10) < 0) e10--;
	while (cmp_abs_pow10(man, exp_unb, e10 + 1) >= 0) e10++;

	int32_t p = e10 + 1 - k;
	BigUInt num, den;
	build_scaled_ratio(man, exp_unb, p, num, den);
	uint64_t q = 0;
	BigUInt rem;
	divmod_small_q(std::move(num), den, q, rem);

	bool inexact = !rem.is_zero();
	bool inc = false;
	if (inexact) {
		if (rnd == 0) {
			BigUInt rem2 = rem;
			rem2.shl_inplace(1);
			int cmp_half = BigUInt::cmp(rem2, den);
			inc = (cmp_half > 0) || (cmp_half == 0 && (q & 1ull) != 0);
		} else if (rnd == 1) {
			inc = false;
		} else if (rnd == 2) {
			inc = sign;
		} else {
			inc = !sign;
		}
	}
	if (inc) q += 1ull;
	if (q >= pow10_u64(k)) {
		q = pow10_u64(k - 1);
		e10 += 1;
	}
	uint64_t digits17 = q * pow10_u64(17 - k);
	return {pack_bcd_words(sign, e10, digits17), inexact, false, false};
}

class LockstepHarness {
public:
	Vtb_fpu_lockstep *tb = nullptr;
	uint64_t clk40_cycles = 0;
	uint64_t ops_run = 0;
	uint64_t mismatches = 0;
	bool verbose = false;
	std::string last_err;

	LockstepHarness() {
		tb = new Vtb_fpu_lockstep;
		tb->clk_80 = 0;
		tb->clk_40 = 0;
		tb->reset = 1;
		tb->fpu_cs = 0;
		tb->dut_cs_en = 1;
		tb->ref_cs_en = 1;
		tb->cpu_as_n = 1;
		tb->cpu_ds_n = 1;
		tb->cpu_rw = 1;
		tb->cpu_siz = 0;
		tb->cpu_addr = 0;
		tb->cpu_wdata = 0;
		tb->eval();
	}

	~LockstepHarness() {
		delete tb;
	}

	void step_clk40() {
		tb->clk_80 = 1;
		tb->clk_40 = 1;
		tb->eval();
		tb->clk_80 = 0;
		tb->eval();
		tb->clk_80 = 1;
		tb->clk_40 = 0;
		tb->eval();
		tb->clk_80 = 0;
		tb->eval();
		clk40_cycles++;
	}

	void hw_reset() {
		tb->reset = 1;
		tb->fpu_cs = 0;
		tb->dut_cs_en = 1;
		tb->ref_cs_en = 1;
		tb->cpu_as_n = 1;
		tb->cpu_ds_n = 1;
		for (int i = 0; i < 8; i++) step_clk40();
		tb->reset = 0;
		step_clk40();
	}

	struct BusRes {
		uint32_t dut_data = 0;
		uint32_t ref_data = 0;
		uint8_t dut_dsack = 3;
		uint8_t ref_dsack = 3;
		bool ok = true;
	};

	BusRes cir_xfer(bool dut_en, bool ref_en, bool rw, uint8_t siz, uint8_t addr, uint32_t wdata) {
		BusRes res;
		tb->dut_cs_en = dut_en ? 1 : 0;
		tb->ref_cs_en = ref_en ? 1 : 0;
		tb->fpu_cs = 1;
		tb->cpu_as_n = 0;
		tb->cpu_ds_n = 0;
		tb->cpu_rw = rw ? 1 : 0;
		tb->cpu_siz = siz & 3;
		tb->cpu_addr = addr & 0x1F;
		tb->cpu_wdata = wdata;

		bool dut_done = !dut_en;
		bool ref_done = !ref_en;
		constexpr int MAX_WAIT = 20000;
		int wait = 0;

		while ((!dut_done || !ref_done) && wait < MAX_WAIT) {
			step_clk40();
			wait++;
			if (!dut_done && (tb->dut_dsack0_n == 0 || tb->dut_dsack1_n == 0)) {
				dut_done = true;
				res.dut_data = tb->dut_rdata;
				res.dut_dsack = static_cast<uint8_t>(((tb->dut_dsack1_n & 1) << 1) | (tb->dut_dsack0_n & 1));
			}
			if (!ref_done && (tb->ref_dsack0_n == 0 || tb->ref_dsack1_n == 0)) {
				ref_done = true;
				res.ref_data = tb->ref_rdata;
				res.ref_dsack = static_cast<uint8_t>(((tb->ref_dsack1_n & 1) << 1) | (tb->ref_dsack0_n & 1));
			}
		}

		tb->fpu_cs = 0;
		tb->cpu_as_n = 1;
		tb->cpu_ds_n = 1;
		tb->dut_cs_en = 1;
		tb->ref_cs_en = 1;
		step_clk40();

		if (!dut_done || !ref_done) {
			res.ok = false;
			char buf[256];
			std::snprintf(buf, sizeof(buf),
			              "CIR timeout rw=%d addr=$%02X dut_done=%d ref_done=%d",
			              rw ? 1 : 0, addr, dut_done ? 1 : 0, ref_done ? 1 : 0);
			fail(buf);
			return res;
		}

		// Verify port size encoding on DSACK[1:0]
		uint8_t exp_dsack = (addr == CIR_OPERAND || addr == CIR_INSTADDR || addr == CIR_OPADDR) ? 0x0 : 0x1;
		if (dut_en && res.dut_dsack != exp_dsack) {
			char buf[192];
			std::snprintf(buf, sizeof(buf),
			              "DUT DSACK port-size mismatch at addr=$%02X: got %u expected %u",
			              addr, res.dut_dsack, exp_dsack);
			fail(buf);
			res.ok = false;
		}
		if (ref_en && res.ref_dsack != exp_dsack) {
			char buf[192];
			std::snprintf(buf, sizeof(buf),
			              "REF DSACK port-size mismatch at addr=$%02X: got %u expected %u",
			              addr, res.ref_dsack, exp_dsack);
			fail(buf);
			res.ok = false;
		}
		return res;
	}

	bool cir_wr16(uint8_t addr, uint16_t val, bool dut_en = true, bool ref_en = true) {
		uint32_t w = (static_cast<uint32_t>(val) << 16) | val;
		return cir_xfer(dut_en, ref_en, false, 2, addr, w).ok;
	}

	bool cir_rd16(uint8_t addr, uint16_t &dut_v, uint16_t &ref_v, bool dut_en = true, bool ref_en = true) {
		BusRes r = cir_xfer(dut_en, ref_en, true, 2, addr, 0);
		dut_v = static_cast<uint16_t>(r.dut_data >> 16);
		ref_v = static_cast<uint16_t>(r.ref_data >> 16);
		return r.ok;
	}

	bool cir_wr32(uint8_t addr, uint32_t val, bool dut_en = true, bool ref_en = true) {
		return cir_xfer(dut_en, ref_en, false, 0, addr, val).ok;
	}

	bool cir_rd32(uint8_t addr, uint32_t &dut_v, uint32_t &ref_v, bool dut_en = true, bool ref_en = true) {
		BusRes r = cir_xfer(dut_en, ref_en, true, 0, addr, 0);
		dut_v = r.dut_data;
		ref_v = r.ref_data;
		return r.ok;
	}

	bool cir_wr_chunk(uint8_t addr, int bytes, uint32_t msb_val, bool dut_en = true, bool ref_en = true) {
		if (bytes == 1) {
			uint32_t b = (msb_val >> 24) & 0xFFu;
			return cir_xfer(dut_en, ref_en, false, 1, addr, b * 0x01010101u).ok;
		}
		if (bytes == 2) {
			uint32_t w = (msb_val >> 16) & 0xFFFFu;
			return cir_xfer(dut_en, ref_en, false, 2, addr, (w << 16) | w).ok;
		}
		return cir_xfer(dut_en, ref_en, false, 0, addr, msb_val).ok;
	}

	bool cir_rd_chunk(uint8_t addr, int bytes, uint32_t &dut_v, uint32_t &ref_v,
	                  bool dut_en = true, bool ref_en = true) {
		uint8_t siz = (bytes == 1) ? 1 : (bytes == 2 ? 2 : 0);
		BusRes r = cir_xfer(dut_en, ref_en, true, siz, addr, 0);
		uint32_t mask = (bytes == 1) ? 0xFF000000u : (bytes == 2 ? 0xFFFF0000u : 0xFFFFFFFFu);
		dut_v = r.dut_data & mask;
		ref_v = r.ref_data & mask;
		return r.ok;
	}

	void fail(const std::string &msg) {
		mismatches++;
		last_err = msg;
		std::printf("  [FAIL #%llu @ op=%llu cyc=%llu] %s\n",
		            static_cast<unsigned long long>(mismatches),
		            static_cast<unsigned long long>(ops_run),
		            static_cast<unsigned long long>(clk40_cycles),
		            msg.c_str());
	}

	// Poll CIR_RESPONSE independently until both enabled sides leave Come-Again ($8900/$C900)
	bool poll_response(bool dut_en, bool ref_en, uint32_t pc_val,
	                   uint16_t &dut_resp, uint16_t &ref_resp,
	                   bool &dut_pc_req, bool &ref_pc_req) {
		bool dut_ready = !dut_en;
		bool ref_ready = !ref_en;
		dut_resp = 0x0802;
		ref_resp = 0x0802;
		dut_pc_req = false;
		ref_pc_req = false;

		constexpr int MAX_POLL = 50000;
		for (int p = 0; p < MAX_POLL; p++) {
			if (dut_ready && ref_ready) return true;
			uint16_t dr = 0, rr = 0;
			if (!cir_rd16(CIR_RESPONSE, dr, rr, !dut_ready, !ref_ready)) return false;

			bool wr_pc_dut = (!dut_ready && (dr & 0x4000u) != 0);
			bool wr_pc_ref = (!ref_ready && (rr & 0x4000u) != 0);
			if (wr_pc_dut) dut_pc_req = true;
			if (wr_pc_ref) ref_pc_req = true;
			if (wr_pc_dut || wr_pc_ref) {
				if (!cir_wr32(CIR_INSTADDR, pc_val, wr_pc_dut, wr_pc_ref)) return false;
			}

			if (!dut_ready) {
				if ((dr & 0xFF00u) != 0x8900u && (dr & 0xFF00u) != 0xC900u) {
					dut_resp = dr;
					dut_ready = true;
				}
			}
			if (!ref_ready) {
				if ((rr & 0xFF00u) != 0x8900u && (rr & 0xFF00u) != 0xC900u) {
					ref_resp = rr;
					ref_ready = true;
				}
			}
		}
		fail("poll_response exceeded MAX_POLL");
		return false;
	}

	// Complete a CIR dialog on both DUT and REF symmetrically cycle-by-cycle until both finish
	bool finish_both_sides(uint32_t pc_val, DialogResult &dut_res, DialogResult &ref_res) {
		dut_res = DialogResult{};
		ref_res = DialogResult{};
		bool dut_done = false;
		bool ref_done = false;
		constexpr int MAX_STEPS = 50000;
		for (int step = 0; step < MAX_STEPS && (!dut_done || !ref_done); step++) {
			uint16_t dr = 0, rr = 0;
			if (!cir_rd16(CIR_RESPONSE, dr, rr, !dut_done, !ref_done)) return false;

			bool wr_pc_d = (!dut_done && (dr & 0x4000u) != 0);
			bool wr_pc_r = (!ref_done && (rr & 0x4000u) != 0);
			if (wr_pc_d) dut_res.pc_req = true;
			if (wr_pc_r) ref_res.pc_req = true;
			if (wr_pc_d || wr_pc_r) {
				if (!cir_wr32(CIR_INSTADDR, pc_val, wr_pc_d, wr_pc_r)) return false;
			}

			auto handle_side = [&](bool is_dut, uint16_t resp, bool &done, DialogResult &res) -> bool {
				if (done) return true;
				if ((resp & 0xFF00u) == 0x8900u || (resp & 0xFF00u) == 0xC900u) {
					return true;
				}
				bool d_en = is_dut;
				bool r_en = !is_dut;
				if ((resp & 0x1C00u) == 0x1C00u) {
					res.took_exc = true;
					res.exc_pre = ((resp & 0x1F00u) == 0x1C00u);
					res.exc_vec = static_cast<uint8_t>(resp & 0xFFu);
					done = true;
					return cir_wr16(CIR_CONTROL, 0x0002u, d_en, r_en);
				}
				if ((resp & 0x1E00u) == 0x0800u) {
					done = true;
					return true;
				}
				if ((resp & 0x1800u) == 0x1000u) {
					int len = resp & 0xFF;
					bool is_dr = (resp & 0x2000u) != 0;
					int pos = 0;
					while (pos < len) {
						int chunk = std::min(4, len - pos);
						if (is_dr) {
							uint32_t dv = 0, rv = 0;
							if (!cir_rd_chunk(CIR_OPERAND, chunk, dv, rv, d_en, r_en)) return false;
							(is_dut ? res.dut_out : res.ref_out).push_back(is_dut ? dv : rv);
						} else {
							if (!cir_wr_chunk(CIR_OPERAND, chunk, 0, d_en, r_en)) return false;
						}
						pos += chunk;
					}
					if ((resp & 0x8000u) == 0) {
						res.ca_released = true;
						done = true;
					}
					return true;
				}
				fail("Unexpected response in finish_both_sides");
				return false;
			};

			if (!handle_side(true, dr, dut_done, dut_res)) return false;
			if (!handle_side(false, rr, ref_done, ref_res)) return false;
		}
		if (!dut_done || !ref_done) {
			fail("finish_both_sides exceeded MAX_STEPS");
			return false;
		}
		return true;
	}

	// Read raw control registers (FPCR/FPSR/FPIAR) on selected side(s) without FNOP sync
	bool read_cr_raw_side(bool dut_en, bool ref_en,
	                      uint32_t &d_fpcr, uint32_t &d_fpsr, uint32_t &d_fpiar,
	                      uint32_t &r_fpcr, uint32_t &r_fpsr, uint32_t &r_fpiar,
	                      uint32_t pc_val = 0x1000u) {
		uint16_t cmd_cr = static_cast<uint16_t>((5u << 13) | (CR_ALL << 10));
		if (!cir_wr16(CIR_COMMAND, cmd_cr, dut_en, ref_en)) return false;
		uint16_t dr = 0, rr = 0;
		bool dpc = false, rpc = false;
		if (!poll_response(dut_en, ref_en, pc_val, dr, rr, dpc, rpc)) return false;
		uint32_t dw[3] = {}, rw[3] = {};
		for (int i = 0; i < 3; i++) {
			if (!cir_rd32(CIR_OPERAND, dw[i], rw[i], dut_en, ref_en)) return false;
		}
		if ((dut_en && (dr & 0x8000u)) || (ref_en && (rr & 0x8000u))) {
			uint16_t dr2 = 0, rr2 = 0;
			if (!poll_response(dut_en && (dr & 0x8000u), ref_en && (rr & 0x8000u),
			                   pc_val, dr2, rr2, dpc, rpc)) return false;
		}
		if (dut_en) {
			d_fpcr = dw[0];
			d_fpsr = dw[1];
			d_fpiar = dw[2];
		}
		if (ref_en) {
			r_fpcr = rw[0];
			r_fpsr = rw[1];
			r_fpiar = rw[2];
		}
		return true;
	}

	// Write control registers (FPCR/FPSR/FPIAR) on selected side(s)
	bool set_cr_side(bool dut_en, bool ref_en, uint32_t fpcr, uint32_t fpsr, uint32_t fpiar,
	                 uint32_t pc_val = 0x1000u) {
		uint16_t cmd_cr = static_cast<uint16_t>((4u << 13) | (CR_ALL << 10));
		if (!cir_wr16(CIR_COMMAND, cmd_cr, dut_en, ref_en)) return false;
		uint16_t dr = 0, rr = 0;
		bool dpc = false, rpc = false;
		if (!poll_response(dut_en, ref_en, pc_val, dr, rr, dpc, rpc)) return false;
		const uint32_t vals[3] = {fpcr, fpsr, fpiar};
		for (int i = 0; i < 3; i++) {
			if (!cir_wr32(CIR_OPERAND, vals[i], dut_en, ref_en)) return false;
		}
		if ((dut_en && (dr & 0x8000u)) || (ref_en && (rr & 0x8000u))) {
			uint16_t dr2 = 0, rr2 = 0;
			if (!poll_response(dut_en && (dr & 0x8000u), ref_en && (rr & 0x8000u),
			                   pc_val, dr2, rr2, dpc, rpc)) return false;
		}
		return true;
	}

	// Read raw FP0..FP7 on selected side(s) without FNOP sync
	bool read_fp_regs_raw_side(bool dut_en, bool ref_en, ArchState &dut_st, ArchState &ref_st,
	                           uint32_t pc_val = 0x1000u) {
		uint16_t cmd_fp = static_cast<uint16_t>((7u << 13) | (2u << 11) | 0xFFu);
		if (!cir_wr16(CIR_COMMAND, cmd_fp, dut_en, ref_en)) return false;
		uint16_t dr = 0, rr = 0;
		bool dpc = false, rpc = false;
		if (!poll_response(dut_en, ref_en, pc_val, dr, rr, dpc, rpc)) return false;
		uint16_t dm = 0, rm = 0;
		if (!cir_rd16(CIR_REGSELECT, dm, rm, dut_en, ref_en)) return false;
		std::vector<uint32_t> d_out(24, 0), r_out(24, 0);
		for (int i = 0; i < 24; i++) {
			if (!cir_rd32(CIR_OPERAND, d_out[i], r_out[i], dut_en, ref_en)) return false;
		}
		if ((dut_en && (dr & 0x8000u)) || (ref_en && (rr & 0x8000u))) {
			uint16_t dr2 = 0, rr2 = 0;
			if (!poll_response(dut_en && (dr & 0x8000u), ref_en && (rr & 0x8000u),
			                   pc_val, dr2, rr2, dpc, rpc)) return false;
		}
		for (int i = 0; i < 8; i++) {
			if (dut_en) {
				dut_st.fp[i].se = static_cast<uint16_t>(d_out[i * 3] >> 16);
				dut_st.fp[i].man = (static_cast<uint64_t>(d_out[i * 3 + 1]) << 32) | d_out[i * 3 + 2];
			}
			if (ref_en) {
				ref_st.fp[i].se = static_cast<uint16_t>(r_out[i * 3] >> 16);
				ref_st.fp[i].man = (static_cast<uint64_t>(r_out[i * 3 + 1]) << 32) | r_out[i * 3 + 2];
			}
		}
		return true;
	}

	static bool is_oracle_ovfl_no_inex2(uint32_t dut_fpsr, uint32_t ref_fpsr) {
		// Oracle mc68882_ref_ext.svh ST_RND_1 omits EXC.INEX2 ($0200) on OVFL ($1000 + AEXC.INEX $08)
		return ((ref_fpsr & 0x00001208u) == 0x00001008u) &&
		       (dut_fpsr == (ref_fpsr | 0x00000200u));
	}

	static bool is_oracle_fmove_p_inex1_vs_inex2(uint32_t dut_fpsr, uint32_t ref_fpsr) {
		// Oracle mc68882_ref_ext.svh MODE_PACK_P sets EXC.INEX1 ($0100) on .P store;
		// MC68881UM/AD §6.1.7 specifies EXC.INEX2 ($0200)
		return ((dut_fpsr & 0x00000300u) == 0x00000200u) &&
		       ((ref_fpsr & 0x00000300u) == 0x00000100u) &&
		       ((dut_fpsr ^ ref_fpsr) == 0x00000300u);
	}

	static bool is_oracle_fmove_p_spurious_inex1(uint32_t dut_fpsr, uint32_t ref_fpsr) {
		// Oracle 10^k divider loses 1 ULP on exact .P conversions, setting spurious EXC.INEX1 ($0100)
		return ((dut_fpsr & 0x0000FF00u) == 0u) &&
		       ((ref_fpsr == (dut_fpsr | 0x00000100u)) ||
		        (ref_fpsr == (dut_fpsr | 0x00000108u)));
	}

	bool sync_oracle_fmove_p_inex(int src_reg, int k_raw, uint32_t pc_val = 0x1000u,
	                              const Ext80 *known_src = nullptr,
	                              const uint32_t *known_fpcr = nullptr,
	                              const std::vector<uint32_t> *dut_out = nullptr) {
		uint32_t d_fpcr = 0, d_fpsr = 0, d_fpiar = 0;
		uint32_t r_fpcr = 0, r_fpsr = 0, r_fpiar = 0;
		if (!read_cr_raw_side(true, true, d_fpcr, d_fpsr, d_fpiar,
		                      r_fpcr, r_fpsr, r_fpiar, pc_val)) {
			return false;
		}
		if (is_oracle_fmove_p_inex1_vs_inex2(d_fpsr, r_fpsr)) {
			return set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val);
		}
		if (is_oracle_fmove_p_spurious_inex1(d_fpsr, r_fpsr)) {
			Ext80 src_val{};
			uint32_t fpcr = r_fpcr;
			if (known_src != nullptr && known_fpcr != nullptr) {
				src_val = *known_src;
				fpcr = *known_fpcr;
			} else {
				ArchState d_st, r_st;
				if (!read_fp_regs_raw_side(false, true, d_st, r_st, pc_val)) {
					return false;
				}
				src_val = r_st.fp[src_reg];
			}
			PackedExactResult exp = compute_exact_fmove_p(src_val, k_raw, fpcr);
			if (!exp.inexact && !exp.operr && !exp.snan &&
			    (dut_out == nullptr || *dut_out == exp.words)) {
				return set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val);
			}
		}
		return true;
	}

	bool check_oracle_inex_exc(uint16_t cmd, bool d_exc, bool r_exc, uint16_t dr, uint16_t rr,
	                           uint32_t pc_val, DialogResult &out, const Ext80 *known_src = nullptr) {
		if (!(d_exc && !r_exc && (dr & 0xFFu) == 49u && (rr & 0x1E00u) == 0x0800u)) {
			return false;
		}
		if (!cir_wr16(CIR_CONTROL, 0x0002u, true, false)) return false;
		uint32_t d_fpcr = 0, d_fpsr = 0, d_fpiar = 0;
		uint32_t r_fpcr = 0, r_fpsr = 0, r_fpiar = 0;
		if (!read_cr_raw_side(true, true, d_fpcr, d_fpsr, d_fpiar, r_fpcr, r_fpsr, r_fpiar, pc_val)) {
			return false;
		}
		// #27: Oracle omits EXC.INEX2 on OVFL when FPCR.INEX2 is enabled and FPCR.OVFL is disabled
		if ((d_fpcr & 0x1200u) == 0x0200u && is_oracle_ovfl_no_inex2(d_fpsr, r_fpsr)) {
			if (!set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val)) return false;
			out.took_exc = true;
			out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
			out.exc_vec = 49u;
			return true;
		}
		// Oracle sets EXC.INEX1 on .P store when FPCR.INEX2 is enabled and FPCR.INEX1 is disabled
		bool is_p_store = ((cmd >> 13) == 3u) &&
		                  ((((cmd >> 10) & 7u) == FMT_P) || (((cmd >> 10) & 7u) == FMT_PDYN));
		if (is_p_store && (d_fpcr & 0x0300u) == 0x0200u &&
		    is_oracle_fmove_p_inex1_vs_inex2(d_fpsr, r_fpsr)) {
			if (!set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val)) return false;
			out.took_exc = true;
			out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
			out.exc_vec = 49u;
			return true;
		}
		uint8_t op = static_cast<uint8_t>(cmd & 0x7Fu);
		if (((cmd >> 13) == 0u) && (d_fpcr & 0x0200u) != 0u && is_transcendental_op(op)) {
			ArchState d_st, r_st;
			if (!read_fp_regs_raw_side(true, true, d_st, r_st, pc_val)) return false;
			int src_reg = (cmd >> 10) & 7;
			int dst_reg = (cmd >> 7) & 7;
			Ext80 src_val = (known_src != nullptr) ? *known_src : r_st.fp[src_reg];

			// #26: Oracle Q4.72 truncation clears EXC.INEX2/AEXC.INEX on small-arg transcendentals and near-1.0 logs
			if (is_oracle_q72_trunc_case(op, src_val)) {
				bool math_unfl = false, math_inex = false;
				Ext80 math_res = eval_trans_ld(op, src_val, false, d_fpcr, &math_unfl, &math_inex);
				bool is_q72_unfl_zero = math_unfl && math_inex && math_res.man == 0 && (math_res.se & 0x7FFFu) == 0;
				if (is_q72_unfl_zero) {
					uint32_t exp_cc = ((math_res.se & 0x8000u) ? 0x08000000u : 0u) | 0x04000000u;
					if (d_st.fp[dst_reg].se == math_res.se && d_st.fp[dst_reg].man == 0 &&
					    (d_fpsr & 0x0F000000u) == exp_cc &&
					    (d_fpsr & 0x00000A28u) == 0x00000A28u &&
					    (d_fpsr & 0x00FFF5D7u) == (r_fpsr & 0x00FFF5D7u)) {
						if (!set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val)) return false;
						out.took_exc = true;
						out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
						out.exc_vec = 49u;
						return true;
					}
				}
				if (((d_fpsr & 0x00000208u) == 0x00000208u) &&
				    ((r_fpsr & 0x00000200u) == 0u) &&
				    ((r_fpsr | 0x00000208u) == d_fpsr)) {
					if (!set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val)) return false;
					out.took_exc = true;
					out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
					out.exc_vec = 49u;
					return true;
				}
			}

			// #12: Oracle 144-bit 2/pi reduction shifts huge trig operands (exp >= 0x4040) to 0, missing INEX2 trap
			if (is_trig_op(op) && ext80_is_huge_exp_ge_4040(src_val)) {
				bool is_sin_cos = (op != 0x0Fu);
				bool dut_cc_ok = ((d_fpsr & 0x03000000u) == 0u) &&
				                 (!is_sin_cos || ((d_fpsr & 0x04000000u) == 0u));
				bool dut_inex_ok = ((d_fpsr & 0x0000FF08u) == 0x00000208u);
				bool ref_no_exc = ((r_fpsr & 0x0000FF00u) == 0u);
				bool rest_match = ((d_fpsr & 0x00FF00F7u) == (r_fpsr & 0x00FF00F7u));
				if (dut_cc_ok && dut_inex_ok && ref_no_exc && rest_match) {
					if (!set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val)) return false;
					out.took_exc = true;
					out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
					out.exc_vec = 49u;
					return true;
				}
			}

			// #2/#3: Oracle unnormalized Q0.72 rr_f_abs72 drops INEX2 near multiples of pi/2
			if (is_trig_op(op) && !ext80_is_huge_exp_ge_4040(src_val) &&
			    !ext80_is_small_exp_lt_3ffd(src_val) && ext80_is_finite(src_val) && src_val.man != 0) {
				bool is_sincos = ((op & 0x78u) == 0x30u);
				int cos_reg = is_sincos ? (op & 7) : -1;
				bool has_near_pi2 = ext80_is_near_pi2_trig_res(op, d_st.fp[dst_reg]) ||
				                    (is_sincos && cos_reg != dst_reg && ext80_is_near_pi2_trig_res(op, d_st.fp[cos_reg]));
				uint32_t exp_cc = ((d_st.fp[dst_reg].se & 0x8000u) ? 0x08000000u : 0u) |
				                  (d_st.fp[dst_reg].man == 0 ? 0x04000000u : 0u);
				if (has_near_pi2 &&
				    ((d_fpsr & 0x00000208u) == 0x00000208u) &&
				    ((r_fpsr & 0x0000FF00u) == 0u) &&
				    ((d_fpsr & 0x0F000000u) == exp_cc) &&
				    ((d_fpsr & 0x00FFFDF7u) == (r_fpsr & 0x00FFFDF7u))) {
					int prec = (d_fpcr >> 6) & 3;
					uint64_t trans_max_ulp = (prec == 1) ? (1ull << 40) : (prec == 2) ? (1ull << 11) : 1ull;
					uint64_t math_ulp = 0;
					bool sin_ok = !ext80_is_near_pi2_trig_res(op, d_st.fp[dst_reg]) ||
					              ext80_equal_ulp(d_st.fp[dst_reg], eval_trans_ld(op, src_val, false, d_fpcr), trans_max_ulp + 1, math_ulp);
					bool cos_ok = !(is_sincos && cos_reg != dst_reg && ext80_is_near_pi2_trig_res(op, d_st.fp[cos_reg])) ||
					              ext80_equal_ulp(d_st.fp[cos_reg], eval_trans_ld(op, src_val, true, d_fpcr), trans_max_ulp + 1, math_ulp);
					if (sin_ok && cos_ok) {
						if (!set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val)) return false;
						out.took_exc = true;
						out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
						out.exc_vec = 49u;
						return true;
					}
				}
			}

			// #5: Oracle omits EXC.INEX2 on FTANH for 23.0 <= |x| < 1e4
			if (op == 0x09u && ext80_is_finite_abs_23_to_1e4(src_val)) {
				uint64_t ulp = 0;
				Ext80 exp_val = expected_tanh_large(src_val, d_fpcr);
				if (((d_fpsr & 0x00000208u) == 0x00000208u) &&
				    ((r_fpsr & 0x0000FF00u) == 0u) &&
				    ((d_fpsr & 0x0FFFFDF7u) == (r_fpsr & 0x0FFFFDF7u)) &&
				    ext80_equal_ulp(d_st.fp[dst_reg], exp_val, 0, ulp)) {
					if (!set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val)) return false;
					out.took_exc = true;
					out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
					out.exc_vec = 49u;
					return true;
				}
			}

			// REF Q4.72 false-exactness (fa_m[7:0] == 0) on finite nonzero genuinely inexact transcendentals
			if (is_trans_genuinely_inexact(op, src_val) &&
			    ((d_fpsr & 0x00000208u) == 0x00000208u) &&
			    ((r_fpsr & 0x00000200u) == 0u) &&
			    ((r_fpsr | 0x00000208u) == d_fpsr)) {
				int prec = (d_fpcr >> 6) & 3;
				uint64_t trans_max_ulp = (prec == 1) ? (1ull << 40) : (prec == 2) ? (1ull << 11) : 1ull;
				bool is_sincos = ((op & 0x78u) == 0x30u);
				int cos_reg = is_sincos ? (op & 7) : -1;
				auto reg_ok = [&](int reg, bool is_cos) -> bool {
					uint64_t u = 0;
					if (ext80_equal_ulp(d_st.fp[reg], r_st.fp[reg], trans_max_ulp, u)) return true;
					Ext80 math_ref = eval_trans_ld(op, src_val, is_cos, d_fpcr);
					return ext80_equal_ulp(d_st.fp[reg], math_ref, trans_max_ulp + 1, u);
				};
				bool dst_ok = reg_ok(dst_reg, false);
				bool cos_ok = !is_sincos || (cos_reg == dst_reg) || reg_ok(cos_reg, true);
				if (dst_ok && cos_ok) {
					if (!set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val)) return false;
					out.took_exc = true;
					out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
					out.exc_vec = 49u;
					return true;
				}
			}
		}
		return false;
	}

	static void normalize_finite_ext80(const Ext80 &x, bool &sign, int32_t &exp_unbiased, uint64_t &man) {
		normalize_finite_ext80_val(x, sign, exp_unbiased, man);
	}

	static bool verify_fmod_frem_exact(const Ext80 &src, const Ext80 &dst, uint32_t fpcr, uint32_t pre_fpsr,
	                                   bool is_frem, const Ext80 &dut_res, uint32_t dut_fpsr,
	                                   bool dut_took_exc, uint8_t dut_exc_vec, std::string &err_out) {
		bool sx = false, sy = false;
		int32_t ex = 0, ey = 0;
		uint64_t mx = 0, my = 0;
		normalize_finite_ext80(src, sx, ex, mx);
		normalize_finite_ext80(dst, sy, ey, my);

		bool qsign = sy ^ sx;
		uint8_t qlow = 0;
		bool res_sign = sy;
		__uint128_t rem = 0;
		int32_t res_e = 0;

		if (ey < ex - 1) {
			rem = my;
			res_e = ey;
		} else if (ey == ex - 1) {
			rem = my;
			res_e = ey;
			if (is_frem && (2 * rem > mx)) {
				rem = static_cast<__uint128_t>(mx) - (rem >> 1);
				qlow = 1;
				res_sign = !sy;
				res_e = ex;
			}
		} else {
			int32_t steps = ey - ex;
			rem = my;
			__uint128_t div = mx;
			for (int32_t i = 0; i <= steps; i++) {
				uint8_t qbit = (rem >= div) ? 1u : 0u;
				if (qbit) rem -= div;
				qlow = static_cast<uint8_t>(((qlow << 1) | qbit) & 0x7Fu);
				if (i < steps) rem <<= 1;
			}
			res_e = ex;
			if (is_frem) {
				bool inc_q = (2 * rem > div) || (2 * rem == div && (qlow & 1u) != 0);
				if (inc_q) {
					rem = div - rem;
					qlow = static_cast<uint8_t>((qlow + 1u) & 0x7Fu);
					res_sign = !sy;
				}
			}
		}

		Ext80 exp_val{};
		uint8_t exp_cc = 0;
		uint8_t exp_exc = 0;
		uint8_t exp_aexc = static_cast<uint8_t>((pre_fpsr >> 3) & 0x1Fu);

		if (rem == 0) {
			exp_val = {static_cast<uint16_t>(res_sign ? 0x8000u : 0x0000u), 0ull};
			exp_cc = static_cast<uint8_t>((res_sign ? 0x8u : 0x0u) | 0x4u);
		} else {
			uint64_t r64 = static_cast<uint64_t>(rem);
			int lz = __builtin_clzll(r64);
			r64 <<= lz;
			res_e -= lz;

			int prec = (fpcr >> 6) & 3;
			int rnd = (fpcr >> 4) & 3;
			int32_t min_exp = (prec == 1) ? -126 : (prec == 2) ? -1022 : -16383;
			int32_t max_exp = (prec == 1) ? 127 : (prec == 2) ? 1023 : 16383;
			int32_t min_sub = (prec == 1) ? -149 : (prec == 2) ? -1074 : -16446;
			uint64_t mask = (prec == 1) ? 0xFFFFFF0000000000ull
			              : (prec == 2) ? 0xFFFFFFFFFFFFF800ull
			                            : 0xFFFFFFFFFFFFFFFFull;
			uint64_t inc_val = (prec == 1) ? 0x0000010000000000ull
			                 : (prec == 2) ? 0x0000000000000800ull
			                               : 0x0000000000000001ull;
			int lsb_bit_idx = (prec == 1) ? 40 : (prec == 2) ? 11 : 0;

			__uint128_t work = static_cast<__uint128_t>(r64) << 12;
			bool sub_sticky = false;
			bool is_tiny = (res_e < min_exp);
			if (is_tiny) {
				if (res_e < min_sub - 2) {
					work = 0;
					sub_sticky = true;
				} else {
					int sh = min_exp - res_e;
					__uint128_t low_mask = (static_cast<__uint128_t>(1) << sh) - 1;
					sub_sticky = (work & low_mask) != 0;
					work >>= sh;
				}
				res_e = min_exp;
			}

			uint64_t w64 = static_cast<uint64_t>(work >> 12);
			uint64_t frac_lo = static_cast<uint64_t>(work & 0xFFFull);
			bool lsb = ((w64 >> lsb_bit_idx) & 1ull) != 0;
			bool g = (lsb_bit_idx > 0) ? (((w64 >> (lsb_bit_idx - 1)) & 1ull) != 0) : ((frac_lo & 0x800u) != 0);
			bool r = (lsb_bit_idx > 1) ? (((w64 >> (lsb_bit_idx - 2)) & 1ull) != 0)
			       : (lsb_bit_idx == 1) ? ((frac_lo & 0x800u) != 0) : ((frac_lo & 0x400u) != 0);
			bool s = sub_sticky;
			if (lsb_bit_idx >= 3) {
				s = s || ((w64 & ((1ull << (lsb_bit_idx - 2)) - 1ull)) != 0) || (frac_lo != 0);
			} else if (lsb_bit_idx == 2) {
				s = s || (frac_lo != 0);
			} else if (lsb_bit_idx == 1) {
				s = s || ((frac_lo & 0x7FFu) != 0);
			} else {
				s = s || ((frac_lo & 0x3FFu) != 0);
			}

			bool lost = g || r || s;
			bool up = (rnd == 0) ? (g && (r || s || lsb))
			        : (rnd == 1) ? false
			        : (rnd == 2) ? (res_sign && lost)
			                     : (!res_sign && lost);

			uint64_t m_round = w64 & mask;
			__uint128_t m_inc = static_cast<__uint128_t>(m_round) + (up ? inc_val : 0ull);
			if ((m_inc >> 64) != 0) {
				m_round = (0x8000000000000000ull | (static_cast<uint64_t>(m_inc) >> 1)) & mask;
				res_e++;
			} else {
				m_round = static_cast<uint64_t>(m_inc);
			}

			if (lost) {
				exp_exc |= 0x02u; // INEX2
				exp_aexc |= 0x01u;
			}
			if (is_tiny) {
				exp_exc |= 0x08u; // UNFL
				if (lost) exp_aexc |= 0x04u;
			}
			if (res_e > max_exp) {
				exp_exc |= 0x12u; // OVFL | INEX2
				exp_aexc |= 0x09u;
				bool to_inf = (rnd == 0) || (rnd == 2 && res_sign) || (rnd == 3 && !res_sign);
				if (to_inf) {
					exp_val = {static_cast<uint16_t>((res_sign ? 0x8000u : 0x0000u) | 0x7FFFu), 0x8000000000000000ull};
					exp_cc = static_cast<uint8_t>((res_sign ? 0x8u : 0x0u) | 0x2u);
				} else {
					exp_val = {static_cast<uint16_t>((res_sign ? 0x8000u : 0x0000u) | (max_exp + 16383)),
					           0xFFFFFFFFFFFFFFFFull & mask};
					exp_cc = static_cast<uint8_t>(res_sign ? 0x8u : 0x0u);
				}
			} else if (m_round == 0) {
				exp_val = {static_cast<uint16_t>(res_sign ? 0x8000u : 0x0000u), 0ull};
				exp_cc = static_cast<uint8_t>((res_sign ? 0x8u : 0x0u) | 0x4u);
			} else {
				if (is_tiny && prec != 0 && (m_round & 0x8000000000000000ull) == 0) {
					int sh = __builtin_clzll(m_round);
					m_round <<= sh;
					res_e = min_exp - sh;
				}
				exp_val = {static_cast<uint16_t>((res_sign ? 0x8000u : 0x0000u) |
				                                 static_cast<uint16_t>(res_e + 16383)),
				           m_round};
				exp_cc = static_cast<uint8_t>(res_sign ? 0x8u : 0x0u);
			}
		}

		uint8_t exp_qbyte = static_cast<uint8_t>((qsign ? 0x80u : 0x00u) | (qlow & 0x7Fu));
		uint32_t exp_fpsr = (static_cast<uint32_t>(exp_cc) << 24) |
		                    (static_cast<uint32_t>(exp_qbyte) << 16) |
		                    (static_cast<uint32_t>(exp_exc) << 8) |
		                    (static_cast<uint32_t>(exp_aexc) << 3);

		uint8_t en = static_cast<uint8_t>((fpcr >> 8) & exp_exc);
		bool exp_trap = (en != 0);
		if (exp_trap != dut_took_exc) {
			char buf[160];
			std::snprintf(buf, sizeof(buf),
			              "FMOD/FREM trap mismatch on REF timeout: dut_exc=%d vec=%u exp_trap=%d exp_exc=$%02X",
			              dut_took_exc ? 1 : 0, dut_exc_vec, exp_trap ? 1 : 0, exp_exc);
			err_out = buf;
			return false;
		}
		uint64_t ulp = 0;
		if (!ext80_equal_ulp(dut_res, exp_val, 0, ulp)) {
			char buf[192];
			std::snprintf(buf, sizeof(buf),
			              "FMOD/FREM result mismatch on REF timeout: dut=%04X_%016llX exp=%04X_%016llX",
			              dut_res.se, static_cast<unsigned long long>(dut_res.man),
			              exp_val.se, static_cast<unsigned long long>(exp_val.man));
			err_out = buf;
			return false;
		}
		if (dut_fpsr != exp_fpsr) {
			char buf[160];
			std::snprintf(buf, sizeof(buf),
			              "FMOD/FREM FPSR mismatch on REF timeout: dut=$%08X exp=$%08X",
			              dut_fpsr, exp_fpsr);
			err_out = buf;
			return false;
		}
		return true;
	}

	bool handle_fmod_frem_drain(uint16_t cmd, uint32_t pc_val, DialogResult &out) {
		uint16_t dr = 0, rr = 0;
		bool dut_idle = false, ref_idle = false;
		uint64_t start_cyc = clk40_cycles;
		while ((clk40_cycles - start_cyc) < 20000ull && (!dut_idle || !ref_idle)) {
			if (!cir_rd16(CIR_RESPONSE, dr, rr, !dut_idle, !ref_idle)) return false;
			bool wr_pc_d = (!dut_idle && (dr & 0x4000u) != 0);
			bool wr_pc_r = (!ref_idle && (rr & 0x4000u) != 0);
			if (wr_pc_d) out.pc_req = true;
			if (wr_pc_d || wr_pc_r) {
				if (!cir_wr32(CIR_INSTADDR, pc_val, wr_pc_d, wr_pc_r)) return false;
			}
			if (!dut_idle && (((dr & 0x1C00u) == 0x1C00u) || ((dr & 0x1E00u) == 0x0800u && (dr & 2u) != 0))) {
				dut_idle = true;
			}
			if (!ref_idle && (((rr & 0x1C00u) == 0x1C00u) || ((rr & 0x1E00u) == 0x0800u && (rr & 2u) != 0))) {
				ref_idle = true;
			}
		}
		if (dut_idle && ref_idle) {
			bool d_exc = (dr & 0x1C00u) == 0x1C00u;
			bool r_exc = (rr & 0x1C00u) == 0x1C00u;
			if (d_exc || r_exc) {
				if (check_oracle_inex_exc(cmd, d_exc, r_exc, dr, rr, pc_val, out)) return true;
				if (d_exc != r_exc || (dr & 0x1FFFu) != (rr & 0x1FFFu)) {
					char buf[192];
					std::snprintf(buf, sizeof(buf),
					              "FMOD/FREM deferred exception mismatch cmd=$%04X dut=$%04X ref=$%04X",
					              cmd, dr, rr);
					fail(buf);
					cir_wr16(CIR_CONTROL, 0x0002u, d_exc, r_exc);
					return false;
				}
				out.took_exc = true;
				out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
				out.exc_vec = static_cast<uint8_t>(dr & 0xFFu);
				return cir_wr16(CIR_CONTROL, 0x0002u, true, true);
			}
			return true;
		}
		if (!dut_idle) {
			fail("DUT timed out on FMOD/FREM");
			return false;
		}

		// REF timed out (>20,000 cycles) on huge-exp_diff FMOD/FREM: abort REF & verify DUT directly
		if (!cir_wr16(CIR_CONTROL, 0x0001u, false, true)) return false;
		bool dut_took_exc = (dr & 0x1C00u) == 0x1C00u;
		uint8_t dut_vec = static_cast<uint8_t>(dr & 0xFFu);
		if (dut_took_exc) {
			out.took_exc = true;
			out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
			out.exc_vec = dut_vec;
			if (!cir_wr16(CIR_CONTROL, 0x0002u, true, false)) return false;
		}

		ArchState dut_st, ref_pre;
		if (!read_cr_raw_side(true, true, dut_st.fpcr, dut_st.fpsr, dut_st.fpiar,
		                      ref_pre.fpcr, ref_pre.fpsr, ref_pre.fpiar, pc_val)) return false;
		if (!read_fp_regs_raw_side(true, true, dut_st, ref_pre, pc_val)) return false;

		int src = (cmd >> 10) & 7;
		int dst = (cmd >> 7) & 7;
		bool is_frem = ((cmd & 0x7Fu) == 0x25u);
		std::string err;
		if (!verify_fmod_frem_exact(ref_pre.fp[src], ref_pre.fp[dst], ref_pre.fpcr, ref_pre.fpsr,
		                            is_frem, dut_st.fp[dst], dut_st.fpsr,
		                            dut_took_exc, dut_vec, err)) {
			fail(err);
			return false;
		}
		// Sync REF FP[dst] and CRs to DUT's verified result
		if (!load_fp_regs_side(false, true, static_cast<uint8_t>(1u << (7 - dst)), dut_st.fp, pc_val)) return false;
		return set_cr_side(false, true, dut_st.fpcr, dut_st.fpsr, dut_st.fpiar, pc_val);
	}

	// Execute a general CIR instruction (CIR_COMMAND) on both DUT and REF in lockstep
	bool exec_cmd(uint16_t cmd, const std::vector<uint32_t> &in_words,
	              uint32_t dyn_reg, uint32_t pc_val, DialogResult &out,
	              bool stop_on_ca0 = true, const Ext80 *known_src = nullptr) {
		ops_run++;
		out = DialogResult{};
		if (!cir_wr16(CIR_COMMAND, cmd, true, true)) return false;

		size_t in_idx = 0;
		for (int phase = 0; phase < 8; phase++) {
			uint16_t dr = 0, rr = 0;
			bool dpc = false, rpc = false;
			if (!poll_response(true, true, pc_val, dr, rr, dpc, rpc)) return false;
			out.pc_req = dpc || rpc;

			if (dpc != rpc) {
				char buf[192];
				std::snprintf(buf, sizeof(buf),
				              "PC-bit mismatch cmd=$%04X dut_pc=%d ref_pc=%d (dut_resp=$%04X ref_resp=$%04X)",
				              cmd, dpc ? 1 : 0, rpc ? 1 : 0, dr, rr);
				fail(buf);
				return false;
			}

			// Check exception primitive
			bool d_exc = (dr & 0x1C00u) == 0x1C00u;
			bool r_exc = (rr & 0x1C00u) == 0x1C00u;
			if (d_exc || r_exc) {
				if (check_oracle_inex_exc(cmd, d_exc, r_exc, dr, rr, pc_val, out, known_src)) {
					return true;
				}
				// REF omits $1Exx Post-Instruction (MC68881UM/AD §7.4.14, §7.5.2) on FMOVE.<fmt> FPn,<ea>
				// and misclassifies FMOVECR as $1Cxx Pre-Instruction instead of $1Dxx (§7.4.12, §7.5.1)
				bool ref_fmove_out_mid = d_exc && r_exc &&
				                         ((cmd >> 13) == 3u) &&
				                         ((dr & 0xBF00u) == 0x1E00u) &&
				                         ((rr & 0xBF00u) == 0x1D00u) &&
				                         ((dr & 0x40FFu) == (rr & 0x40FFu));
				bool ref_fmovecr_pre = d_exc && r_exc &&
				                       ((cmd & 0xFC00u) == 0x5C00u) &&
				                       ((dr & 0xBF00u) == 0x1D00u) &&
				                       ((rr & 0xBF00u) == 0x1C00u) &&
				                       ((dr & 0x40FFu) == (rr & 0x40FFu));
				if (ref_fmove_out_mid || ref_fmovecr_pre) {
					out.took_exc = true;
					out.exc_pre = false;
					out.exc_vec = static_cast<uint8_t>(dr & 0xFFu);
					return cir_wr16(CIR_CONTROL, 0x0002u, true, true);
				}
				if (d_exc != r_exc || (dr & 0x1FFFu) != (rr & 0x1FFFu)) {
					char buf[192];
					std::snprintf(buf, sizeof(buf),
					              "Exception mismatch cmd=$%04X dut_resp=$%04X ref_resp=$%04X",
					              cmd, dr, rr);
					fail(buf);
					if (d_exc || r_exc) cir_wr16(CIR_CONTROL, 0x0002u, d_exc, r_exc);
					return false;
				}
				out.took_exc = true;
				out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
				out.exc_vec = static_cast<uint8_t>(dr & 0xFFu);
				return cir_wr16(CIR_CONTROL, 0x0002u, true, true);
			}

			// Allow post-instruction CA=1 vs CA=0 on FMOVE.<fmt> store when Oracle omits EXC.INEX2 on OVFL (#27)
			// or sets EXC.INEX1 instead of EXC.INEX2 on FMOVE.P store (MC68881UM/AD §6.1.7)
			bool is_fmove_p_store = ((cmd >> 13) == 3u) &&
			                        ((((cmd >> 10) & 7u) == FMT_P) || (((cmd >> 10) & 7u) == FMT_PDYN));
			bool xfer_out_ovfl_inex2 = ((cmd >> 13) == 3u) &&
			                           ((dr & 0x3FFFu) == (rr & 0x3FFFu)) &&
			                           ((dr & 0x3800u) == 0x3000u) &&
			                           ((dr & 0x8000u) != 0) && ((rr & 0x8000u) == 0);
			bool xfer_out_ref_p_inex1 = is_fmove_p_store &&
			                            ((dr & 0x3FFFu) == (rr & 0x3FFFu)) &&
			                            ((dr & 0x3800u) == 0x3000u) &&
			                            ((dr & 0x8000u) == 0) && ((rr & 0x8000u) != 0);

			// Mask PC bit when comparing response primitive class/parameters
			if (!xfer_out_ovfl_inex2 && !xfer_out_ref_p_inex1 && (dr & 0xBFFFu) != (rr & 0xBFFFu)) {
				char buf[192];
				std::snprintf(buf, sizeof(buf),
				              "CIR_RESPONSE mismatch cmd=$%04X dut=$%04X ref=$%04X", cmd, dr, rr);
				fail(buf);
				return false;
			}

			// Null ($0800 / $0802)
			if ((dr & 0x1E00u) == 0x0800u) {
				uint8_t op = static_cast<uint8_t>(cmd & 0x7Fu);
				bool is_rem = (((cmd >> 13) == 0u) || (((cmd >> 13) == 2u) && (((cmd >> 10) & 7u) != 7u))) &&
				              (op == 0x21u || op == 0x25u);
				if (is_rem) return handle_fmod_frem_drain(cmd, pc_val, out);
				return true;
			}

			// Transfer Single CPU Register ($8C0r / $CC0r)
			if ((dr & 0x1F00u) == 0x0C00u) {
				if (!cir_wr32(CIR_OPERAND, dyn_reg, true, true)) return false;
				if ((dr & 0x8000u) == 0) return true;
				continue;
			}

			// Transfer Multiple Coprocessor Registers (FMOVEM.X: $210C / $810C)
			if ((dr & 0x1F00u) == 0x0100u) {
				uint16_t dmask = 0, rmask = 0;
				if (!cir_rd16(CIR_REGSELECT, dmask, rmask, true, true)) return false;
				if (dmask != rmask) {
					char buf[160];
					std::snprintf(buf, sizeof(buf),
					              "FMOVEM CIR_REGSELECT mismatch cmd=$%04X dut=$%04X ref=$%04X",
					              cmd, dmask, rmask);
					fail(buf);
					return false;
				}
				uint8_t regbits = static_cast<uint8_t>(dmask >> 8);
				int nregs = __builtin_popcount(regbits);
				bool is_dr = (dr & 0x2000u) != 0;
				for (int i = 0; i < nregs * 3; i++) {
					if (is_dr) {
						uint32_t dv = 0, rv = 0;
						if (!cir_rd32(CIR_OPERAND, dv, rv, true, true)) return false;
						out.dut_out.push_back(dv);
						out.ref_out.push_back(rv);
					} else {
						uint32_t w = (in_idx < in_words.size()) ? in_words[in_idx++] : 0;
						if (!cir_wr32(CIR_OPERAND, w, true, true)) return false;
					}
				}
				if ((dr & 0x8000u) == 0) return true;
				continue;
			}

			// Evaluate EA & Transfer Data ($1000..$17FF / $3000..$37FF + CA/PC)
			if ((dr & 0x1800u) == 0x1000u) {
				int len = dr & 0xFF;
				bool is_dr = (dr & 0x2000u) != 0;
				int pos = 0;
				while (pos < len) {
					int chunk = std::min(4, len - pos);
					if (is_dr) {
						uint32_t dv = 0, rv = 0;
						if (!cir_rd_chunk(CIR_OPERAND, chunk, dv, rv, true, true)) return false;
						out.dut_out.push_back(dv);
						out.ref_out.push_back(rv);
					} else {
						uint32_t w = (in_idx < in_words.size()) ? in_words[in_idx++] : 0;
						if (!cir_wr_chunk(CIR_OPERAND, chunk, w, true, true)) return false;
					}
					pos += chunk;
				}
				if (xfer_out_ovfl_inex2) {
					uint16_t dr2 = 0, rr2 = 0;
					bool dpc2 = false, rpc2 = false;
					if (!poll_response(true, false, pc_val, dr2, rr2, dpc2, rpc2)) return false;
					bool d2_exc = (dr2 & 0x1C00u) == 0x1C00u;
					if (check_oracle_inex_exc(cmd, d2_exc, false, dr2, 0x0802u, pc_val, out)) {
						return true;
					}
					char buf[192];
					std::snprintf(buf, sizeof(buf),
					              "FMOVE store CA mismatch cmd=$%04X dut=$%04X($%04X) ref=$%04X",
					              cmd, dr, dr2, rr);
					fail(buf);
					if (d2_exc) cir_wr16(CIR_CONTROL, 0x0002u, true, false);
					return false;
				}
				if (xfer_out_ref_p_inex1) {
					uint16_t dr2 = 0, rr2 = 0;
					bool dpc2 = false, rpc2 = false;
					if (!poll_response(false, true, pc_val, dr2, rr2, dpc2, rpc2)) return false;
					bool r2_exc = (rr2 & 0x1C00u) == 0x1C00u;
					if (r2_exc && (rr2 & 0xFFu) == 49u) {
						if (!cir_wr16(CIR_CONTROL, 0x0002u, false, true)) return false;
						uint32_t d_fpcr = 0, d_fpsr = 0, d_fpiar = 0;
						uint32_t r_fpcr = 0, r_fpsr = 0, r_fpiar = 0;
						if (!read_cr_raw_side(true, true, d_fpcr, d_fpsr, d_fpiar,
						                      r_fpcr, r_fpsr, r_fpiar, pc_val)) {
							return false;
						}
						if ((r_fpcr & 0x0300u) == 0x0100u &&
						    is_oracle_fmove_p_inex1_vs_inex2(d_fpsr, r_fpsr)) {
							return set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val);
						}
						if ((r_fpcr & 0x0100u) != 0u &&
						    is_oracle_fmove_p_spurious_inex1(d_fpsr, r_fpsr)) {
							ArchState d_st, r_st;
							if (!read_fp_regs_raw_side(false, true, d_st, r_st, pc_val)) {
								return false;
							}
							int src_reg = (cmd >> 7) & 7;
							int k_raw = (((cmd >> 10) & 7u) == FMT_P)
							          ? (cmd & 0x7Fu)
							          : static_cast<int>(dyn_reg & 0x7Fu);
							PackedExactResult exp = compute_exact_fmove_p(r_st.fp[src_reg], k_raw, r_fpcr);
							if (!exp.inexact && !exp.operr && !exp.snan && out.dut_out == exp.words) {
								return set_cr_side(false, true, r_fpcr, d_fpsr, r_fpiar, pc_val);
							}
						}
					}
					char buf[192];
					std::snprintf(buf, sizeof(buf),
					              "FMOVE.P store REF CA mismatch cmd=$%04X dut=$%04X ref=$%04X($%04X)",
					              cmd, dr, rr, rr2);
					fail(buf);
					if (r2_exc) cir_wr16(CIR_CONTROL, 0x0002u, false, true);
					return false;
				}
				if ((dr & 0x8000u) == 0) {
					out.ca_released = true;
					uint8_t op = static_cast<uint8_t>(cmd & 0x7Fu);
					bool is_rem = (((cmd >> 13) == 0u) || (((cmd >> 13) == 2u) && (((cmd >> 10) & 7u) != 7u))) &&
					              (op == 0x21u || op == 0x25u);
					if (is_rem) return handle_fmod_frem_drain(cmd, pc_val, out);
					if (stop_on_ca0) return true;
					// Otherwise drain via FNOP if caller wants synchronous completion
					return exec_cond(0x0000u, pc_val, out);
				}
				continue;
			}

			char buf[160];
			std::snprintf(buf, sizeof(buf), "Unknown CIR_RESPONSE $%04X for cmd=$%04X", dr, cmd);
			fail(buf);
			return false;
		}
		fail("exec_cmd phase overflow");
		return false;
	}

	// Execute CIR_CONDITION (FBcc/FScc/FDBcc/FTRAPcc/FNOP)
	bool exec_cond(uint16_t cond, uint32_t pc_val, DialogResult &out) {
		ops_run++;
		out = DialogResult{};
		if (!cir_wr16(CIR_CONDITION, cond & 0x3Fu, true, true)) return false;

		uint16_t dr = 0, rr = 0;
		bool dpc = false, rpc = false;
		if (!poll_response(true, true, pc_val, dr, rr, dpc, rpc)) return false;
		out.pc_req = dpc || rpc;
		if (dpc != rpc) {
			char buf[160];
			std::snprintf(buf, sizeof(buf),
			              "CIR_CONDITION PC-bit mismatch cond=$%02X dut_pc=%d ref_pc=%d",
			              cond, dpc ? 1 : 0, rpc ? 1 : 0);
			fail(buf);
			return false;
		}

		bool d_exc = (dr & 0x1C00u) == 0x1C00u;
		bool r_exc = (rr & 0x1C00u) == 0x1C00u;
		if (d_exc || r_exc) {
			if (check_oracle_inex_exc(0x0000u, d_exc, r_exc, dr, rr, pc_val, out)) {
				return true;
			}
			if (d_exc != r_exc || (dr & 0x1FFFu) != (rr & 0x1FFFu)) {
				char buf[160];
				std::snprintf(buf, sizeof(buf),
				              "CIR_CONDITION exception mismatch cond=$%02X dut=$%04X ref=$%04X",
				              cond, dr, rr);
				fail(buf);
				cir_wr16(CIR_CONTROL, 0x0002u, d_exc, r_exc);
				return false;
			}
			out.took_exc = true;
			out.exc_pre = ((dr & 0x1F00u) == 0x1C00u);
			out.exc_vec = static_cast<uint8_t>(dr & 0xFFu);
			return cir_wr16(CIR_CONTROL, 0x0002u, true, true);
		}

		if ((dr & 0xBFFFu) != (rr & 0xBFFFu)) {
			char buf[160];
			std::snprintf(buf, sizeof(buf),
			              "CIR_CONDITION result mismatch cond=$%02X dut=$%04X ref=$%04X",
			              cond, dr, rr);
			fail(buf);
			return false;
		}
		out.cond_true = (dr & 1u) != 0;
		return true;
	}

	// Drain any deferred pre-instruction exception (from CA=0 concurrent op) via FNOP
	bool sync_deferred(uint32_t pc_val, DialogResult &out) {
		return exec_cond(0x0000u, pc_val, out);
	}

	// Read full architectural state (FPCR, FPSR, FPIAR, FP0..FP7)
	bool read_arch_state(ArchState &dut_st, ArchState &ref_st, uint32_t pc_val = 0x1000u) {
		DialogResult dr;
		// Flush any pending CU op or deferred exception first
		if (!sync_deferred(pc_val, dr)) return false;

		// FMOVEM.L FPCR|FPSR|FPIAR, <ea> (type 5, mask 7)
		uint16_t cmd_cr = static_cast<uint16_t>((5u << 13) | (CR_ALL << 10));
		if (!exec_cmd(cmd_cr, {}, 0, pc_val, dr)) return false;
		if (dr.dut_out.size() != 3 || dr.ref_out.size() != 3) {
			fail("FMOVEM.L CR read returned wrong word count");
			return false;
		}
		dut_st.fpcr = dr.dut_out[0];
		dut_st.fpsr = dr.dut_out[1];
		dut_st.fpiar = dr.dut_out[2];
		ref_st.fpcr = dr.ref_out[0];
		ref_st.fpsr = dr.ref_out[1];
		ref_st.fpiar = dr.ref_out[2];

		// FMOVEM.X FP0..FP7, <ea> (type 7, mode 2 = static control/postinc -> bit0=FP0..bit7=FP7 or bit7=FP0)
		// MC68882 UM: static control/postinc (mode=2): bit 7 = FP0 .. bit 0 = FP7
		uint16_t cmd_fp = static_cast<uint16_t>((7u << 13) | (2u << 11) | 0xFFu);
		if (!exec_cmd(cmd_fp, {}, 0, pc_val, dr)) return false;
		if (dr.dut_out.size() != 24 || dr.ref_out.size() != 24) {
			fail("FMOVEM.X FP0..FP7 read returned wrong word count");
			return false;
		}
		for (int i = 0; i < 8; i++) {
			dut_st.fp[i].se = static_cast<uint16_t>(dr.dut_out[i * 3] >> 16);
			dut_st.fp[i].man = (static_cast<uint64_t>(dr.dut_out[i * 3 + 1]) << 32) | dr.dut_out[i * 3 + 2];
			ref_st.fp[i].se = static_cast<uint16_t>(dr.ref_out[i * 3] >> 16);
			ref_st.fp[i].man = (static_cast<uint64_t>(dr.ref_out[i * 3 + 1]) << 32) | dr.ref_out[i * 3 + 2];
		}
		return true;
	}

	static bool ext80_equal_ulp(const Ext80 &dut, const Ext80 &ref, uint64_t max_ulp, uint64_t &ulp_out) {
		ulp_out = 0;
		if (dut.se == ref.se && dut.man == ref.man) return true;

		uint16_t de = dut.se & 0x7FFFu;
		uint16_t re = ref.se & 0x7FFFu;
		if (de == 0x7FFFu || re == 0x7FFFu) {
			// Per MC68881UM/AD §3.2.4, Inf J-bit (bit 63) is don't-care when exp==0x7FFF, frac[62:0]==0, signs match
			if (de == 0x7FFFu && re == 0x7FFFu && (dut.se == ref.se)) {
				bool d_nan = (dut.man & 0x7FFFFFFFFFFFFFFFull) != 0;
				bool r_nan = (ref.man & 0x7FFFFFFFFFFFFFFFull) != 0;
				if (!d_nan && !r_nan) return true;
			}
			ulp_out = UINT64_MAX;
			return false;
		}
		if (max_ulp == 0) {
			ulp_out = UINT64_MAX;
			return false;
		}

		// Sign must match (even for +/-0)
		if ((dut.se >> 15) != (ref.se >> 15)) {
			ulp_out = UINT64_MAX;
			return false;
		}
		if (de == re) {
			ulp_out = (dut.man > ref.man) ? (dut.man - ref.man) : (ref.man - dut.man);
			return ulp_out <= max_ulp;
		}
		// Adjacent normalized exponent boundary
		if (de == re + 1 && (dut.man >> 63) == 1 && (ref.man >> 63) == 1) {
			__uint128_t dm = static_cast<__uint128_t>(dut.man) << 1;
			__uint128_t rm = ref.man;
			__uint128_t diff = (dm > rm) ? (dm - rm) : (rm - dm);
			ulp_out = (diff > UINT64_MAX) ? UINT64_MAX : static_cast<uint64_t>(diff);
			return diff <= max_ulp;
		}
		if (re == de + 1 && (dut.man >> 63) == 1 && (ref.man >> 63) == 1) {
			__uint128_t rm = static_cast<__uint128_t>(ref.man) << 1;
			__uint128_t dm = dut.man;
			__uint128_t diff = (rm > dm) ? (rm - dm) : (dm - rm);
			ulp_out = (diff > UINT64_MAX) ? UINT64_MAX : static_cast<uint64_t>(diff);
			return diff <= max_ulp;
		}
		ulp_out = UINT64_MAX;
		return false;
	}

	static bool is_oracle_q72_trunc_op(uint8_t op) {
		switch (op) {
			case 0x02: case 0x06: case 0x08: case 0x09:
			case 0x0A: case 0x0C: case 0x0D: case 0x0E:
			case 0x0F: case 0x10: case 0x11: case 0x12:
			case 0x14: case 0x15: case 0x16: case 0x19:
			case 0x1C: case 0x1D:
				return true;
			default:
				return (op & 0x78u) == 0x30u;
		}
	}

	static bool is_transcendental_op(uint8_t op) {
		return is_oracle_q72_trunc_op(op);
	}

	static bool is_log_op(uint8_t op) {
		return op == 0x14u || op == 0x15u || op == 0x16u;
	}

	static bool is_trig_op(uint8_t op) {
		return op == 0x0Eu || op == 0x0Fu || op == 0x1Du || ((op & 0x78u) == 0x30u);
	}

	static bool ext80_is_small_exp_lt_3ffd(const Ext80 &x) {
		uint16_t raw_e = x.se & 0x7FFFu;
		if (raw_e == 0x7FFFu || x.man == 0) return false;
		int32_t exp_unb = 0;
		bool sign = false;
		uint64_t man = 0;
		normalize_finite_ext80(x, sign, exp_unb, man);
		return (exp_unb + 16383) < 0x3FFD;
	}

	static bool ext80_is_near_one_lt_2m2(const Ext80 &x) {
		uint16_t raw_e = x.se & 0x7FFFu;
		if (raw_e == 0x7FFFu || x.man == 0 || (x.se & 0x8000u) != 0) return false;
		bool sign = false;
		int32_t exp_unb = 0;
		uint64_t man = 0;
		normalize_finite_ext80(x, sign, exp_unb, man);
		if (exp_unb == -1) return man >= 0xC000000000000000ull;
		if (exp_unb == 0)  return (man > 0x8000000000000000ull) && (man <= 0xA000000000000000ull);
		return false;
	}

	static bool ext80_is_abs_near_one_lt_one(const Ext80 &x) {
		uint16_t raw_e = x.se & 0x7FFFu;
		if (raw_e == 0x7FFFu || x.man == 0) return false;
		bool sign = false;
		int32_t exp_unb = 0;
		uint64_t man = 0;
		normalize_finite_ext80(x, sign, exp_unb, man);
		return (exp_unb == -1) && (man >= 0xC000000000000000ull);
	}

	static bool is_oracle_q72_trunc_case(uint8_t op, const Ext80 &src_x) {
		if (is_log_op(op)) return ext80_is_near_one_lt_2m2(src_x);
		if ((op == 0x1Cu || op == 0x0Cu) && ext80_is_abs_near_one_lt_one(src_x)) return true;
		return is_oracle_q72_trunc_op(op) && ext80_is_small_exp_lt_3ffd(src_x);
	}

	static bool is_exact_integer_ext80(int32_t exp_unb, uint64_t man) {
		if (exp_unb < 0) return false;
		if (exp_unb >= 63) return true;
		uint64_t frac_mask = (1ull << (63 - exp_unb)) - 1ull;
		return (man & frac_mask) == 0;
	}

	static bool is_exact_pow10_ext80(int32_t exp_unb, uint64_t man) {
		if (exp_unb < 0 || exp_unb > 89) return false;
		uint64_t p5 = 1;
		for (int32_t n = 0; n <= 27; n++) {
			int lz = __builtin_clzll(p5);
			int32_t p10_exp = n + (63 - lz);
			uint64_t p10_man = p5 << lz;
			if (exp_unb == p10_exp && man == p10_man) return true;
			if (n < 27) p5 *= 5ull;
		}
		return false;
	}

	static bool is_trans_genuinely_inexact(uint8_t op, const Ext80 &src_x) {
		if (!is_transcendental_op(op)) return false;
		if (!ext80_is_finite(src_x) || src_x.man == 0) return false;
		bool sign = false;
		int32_t exp_unb = 0;
		uint64_t man = 0;
		normalize_finite_ext80(src_x, sign, exp_unb, man);

		switch (op) {
			case 0x06: // FLOGNP1: domain x > -1.0
				return !(sign && (exp_unb > 0 || (exp_unb == 0 && man >= 0x8000000000000000ull)));
			case 0x0C: // FASIN: domain |x| <= 1.0
				return !(exp_unb > 0 || (exp_unb == 0 && man > 0x8000000000000000ull));
			case 0x1C: // FACOS: domain |x| <= 1.0, exact at +1.0
				if (exp_unb > 0 || (exp_unb == 0 && man > 0x8000000000000000ull)) return false;
				return !(!sign && exp_unb == 0 && man == 0x8000000000000000ull);
			case 0x0D: // FATANH: domain |x| < 1.0
				return exp_unb < 0;
			case 0x14: // FLOGN: domain x > 0, exact at +1.0
				if (sign) return false;
				return !(exp_unb == 0 && man == 0x8000000000000000ull);
			case 0x15: // FLOG10: domain x > 0, exact at 10^n (0 <= n <= 27)
				if (sign) return false;
				return !is_exact_pow10_ext80(exp_unb, man);
			case 0x16: // FLOG2: domain x > 0, exact at 2^k
				if (sign) return false;
				return man != 0x8000000000000000ull;
			case 0x11: // FTWOTOX: exact for integer x
				return !is_exact_integer_ext80(exp_unb, man);
			case 0x12: // FTENTOX: exact for integer 0 <= x <= 27
				if (!sign && exp_unb >= 0 && exp_unb <= 4 && is_exact_integer_ext80(exp_unb, man)) {
					uint64_t val = man >> (63 - exp_unb);
					if (val <= 27ull) return false;
				}
				return true;
			default:
				return true;
		}
	}

	static bool ext80_is_huge_exp_ge_4040(const Ext80 &x) {
		uint16_t raw_e = x.se & 0x7FFFu;
		if (raw_e == 0x7FFFu || x.man == 0) return false;
		int32_t exp_unb = 0;
		bool sign = false;
		uint64_t man = 0;
		normalize_finite_ext80(x, sign, exp_unb, man);
		return (exp_unb + 16383) >= 0x4040;
	}

	static bool ext80_is_finite(const Ext80 &x) {
		return (x.se & 0x7FFFu) != 0x7FFFu;
	}

	static bool ext80_is_finite_and_le_one(const Ext80 &x) {
		uint16_t raw_e = x.se & 0x7FFFu;
		if (raw_e == 0x7FFFu) return false;
		if (x.man == 0) return true;
		bool sign = false;
		int32_t exp_unb = 0;
		uint64_t man = 0;
		normalize_finite_ext80(x, sign, exp_unb, man);
		return (exp_unb < 0) || (exp_unb == 0 && man == 0x8000000000000000ull);
	}

	static bool ext80_is_near_pi2_trig_res(uint8_t op, const Ext80 &x) {
		if ((x.se & 0x7FFFu) == 0x7FFFu) return false;
		if (x.man == 0) return true;
		bool sign = false;
		int32_t exp_unb = 0;
		uint64_t man = 0;
		normalize_finite_ext80(x, sign, exp_unb, man);
		if (op == 0x0Fu && exp_unb >= 4) return true; // |FTAN| >= 16.0 (exp >= 0x4003)
		return exp_unb < -5; // |res| < 2^-5 (exp <= 0x3FF9), covers Q0.72/Q4.72 truncation near pi/2 and k*pi
	}

	static bool ext80_is_finite_abs_23_to_1e4(const Ext80 &x) {
		if ((x.se & 0x7FFFu) == 0x7FFFu || x.man == 0) return false;
		bool sign = false;
		int32_t exp_unb = 0;
		uint64_t man = 0;
		normalize_finite_ext80(x, sign, exp_unb, man);
		bool ge_23 = (exp_unb > 4) || (exp_unb == 4 && man >= 0xB800000000000000ull);
		bool lt_1e4 = (exp_unb < 13) || (exp_unb == 13 && man < 0x9C40000000000000ull);
		return ge_23 && lt_1e4;
	}

	static Ext80 expected_tanh_large(const Ext80 &src_x, uint32_t fpcr) {
		bool sign = (src_x.se & 0x8000u) != 0;
		int prec = (fpcr >> 6) & 3;
		int rnd = (fpcr >> 4) & 3;
		bool toward_zero = (rnd == 1) || (rnd == 2 && !sign) || (rnd == 3 && sign);
		if (!toward_zero) {
			return {static_cast<uint16_t>(sign ? 0xBFFFu : 0x3FFFu), 0x8000000000000000ull};
		}
		uint64_t man = (prec == 1) ? 0xFFFFFF0000000000ull
		             : (prec == 2) ? 0xFFFFFFFFFFFFF800ull
		                           : 0xFFFFFFFFFFFFFFFFull;
		return {static_cast<uint16_t>(sign ? 0xBFFEu : 0x3FFEu), man};
	}

	static Ext80 round_ext80_to_fpcr(const Ext80 &val, uint32_t fpcr, bool tiny_lost,
	                                 bool *underflow_out = nullptr, bool *inexact_out = nullptr) {
		if (underflow_out) *underflow_out = false;
		if (inexact_out) *inexact_out = tiny_lost;
		uint16_t raw_e = val.se & 0x7FFFu;
		if (raw_e == 0x7FFFu) {
			if ((val.man & 0x7FFFFFFFFFFFFFFFull) != 0) {
				return {val.se, val.man | 0x4000000000000000ull};
			}
			return val;
		}
		bool sign = (val.se & 0x8000u) != 0;
		if (val.man == 0) {
			return {static_cast<uint16_t>(sign ? 0x8000u : 0x0000u), 0ull};
		}

		int prec = (fpcr >> 6) & 3;
		int rnd = (fpcr >> 4) & 3;
		if (prec == 0 || prec == 3) {
			if (raw_e == 0 && underflow_out) *underflow_out = true;
			return val;
		}

		int32_t exp_unb = 0;
		uint64_t man = 0;
		bool tmp_sign = false;
		normalize_finite_ext80(val, tmp_sign, exp_unb, man);

		int32_t min_exp = (prec == 1) ? -126 : -1022;
		int32_t max_exp = (prec == 1) ? 127 : 1023;
		int32_t min_sub = (prec == 1) ? -149 : -1074;
		uint64_t mask = (prec == 1) ? 0xFFFFFF0000000000ull : 0xFFFFFFFFFFFFF800ull;
		uint64_t inc_val = (prec == 1) ? 0x0000010000000000ull : 0x0000000000000800ull;
		int lsb_bit_idx = (prec == 1) ? 40 : 11;

		__uint128_t work = static_cast<__uint128_t>(man) << 12;
		bool sub_sticky = tiny_lost;
		bool is_tiny = (exp_unb < min_exp);
		if (is_tiny) {
			if (exp_unb < min_sub - 2) {
				work = 0;
				sub_sticky = true;
			} else {
				int sh = min_exp - exp_unb;
				__uint128_t low_mask = (static_cast<__uint128_t>(1) << sh) - 1;
				sub_sticky = sub_sticky || ((work & low_mask) != 0);
				work >>= sh;
			}
			exp_unb = min_exp;
		}

		uint64_t w64 = static_cast<uint64_t>(work >> 12);
		uint64_t frac_lo = static_cast<uint64_t>(work & 0xFFFull);
		bool lsb = ((w64 >> lsb_bit_idx) & 1ull) != 0;
		bool g = ((w64 >> (lsb_bit_idx - 1)) & 1ull) != 0;
		bool r = ((w64 >> (lsb_bit_idx - 2)) & 1ull) != 0;
		bool s = sub_sticky || ((w64 & ((1ull << (lsb_bit_idx - 2)) - 1ull)) != 0) || (frac_lo != 0);
		bool lost = g || r || s;
		bool up = (rnd == 0) ? (g && (r || s || lsb))
		        : (rnd == 1) ? false
		        : (rnd == 2) ? (sign && lost)
		                     : (!sign && lost);

		uint64_t m_round = w64 & mask;
		__uint128_t m_inc = static_cast<__uint128_t>(m_round) + (up ? inc_val : 0ull);
		if ((m_inc >> 64) != 0) {
			m_round = (0x8000000000000000ull | (static_cast<uint64_t>(m_inc) >> 1)) & mask;
			exp_unb++;
		} else {
			m_round = static_cast<uint64_t>(m_inc);
		}

		if (inexact_out) *inexact_out = lost;
		if (underflow_out) *underflow_out = is_tiny;

		if (exp_unb > max_exp) {
			if (inexact_out) *inexact_out = true;
			bool to_inf = (rnd == 0) || (rnd == 2 && sign) || (rnd == 3 && !sign);
			if (to_inf) {
				return {static_cast<uint16_t>((sign ? 0x8000u : 0x0000u) | 0x7FFFu), 0x8000000000000000ull};
			}
			return {static_cast<uint16_t>((sign ? 0x8000u : 0x0000u) | (max_exp + 16383)),
			        0xFFFFFFFFFFFFFFFFull & mask};
		}
		if (m_round == 0) {
			return {static_cast<uint16_t>(sign ? 0x8000u : 0x0000u), 0ull};
		}
		if (is_tiny && (m_round & 0x8000000000000000ull) == 0) {
			int sh = __builtin_clzll(m_round);
			m_round <<= sh;
			exp_unb = min_exp - sh;
		}
		return {static_cast<uint16_t>((sign ? 0x8000u : 0x0000u) | static_cast<uint16_t>(exp_unb + 16383)),
		        m_round};
	}

	static Ext80 eval_trans_ld(uint8_t op, const Ext80 &x, bool is_cos, uint32_t fpcr,
	                           bool *underflow_out = nullptr, bool *inexact_out = nullptr) {
		bool sign = false;
		int32_t exp_unb = 0;
		uint64_t man = 0;
		normalize_finite_ext80(x, sign, exp_unb, man);
		long double lx = std::ldexpl(static_cast<long double>(man), exp_unb - 63);
		if (sign) lx = -lx;

		int rnd = (fpcr >> 4) & 3;
		int host_rnd = (rnd == 1) ? FE_TOWARDZERO
		             : (rnd == 2) ? FE_DOWNWARD
		             : (rnd == 3) ? FE_UPWARD
		                          : FE_TONEAREST;

		// Small-argument Taylor evaluation in FE_TONEAREST + single directed add avoids libm multi-ULP drift
		bool handled_small = false;
		bool tiny_lost = false;
		long double res = 0.0L;
		if (man != 0 && exp_unb <= -16 &&
		    (op == 0x02u || op == 0x06u || op == 0x08u || op == 0x09u ||
		     op == 0x0Au || op == 0x0Cu || op == 0x0Du || op == 0x0Eu ||
		     op == 0x0Fu || ((op & 0x78u) == 0x30u && !is_cos))) {
			handled_small = true;
			tiny_lost = true;
			int delta_sign = (op == 0x08u) ? 1
			               : (op == 0x06u) ? -1
			               : (op == 0x02u || op == 0x0Cu || op == 0x0Du || op == 0x0Fu)
			                 ? (sign ? -1 : 1)
			                 : (sign ? 1 : -1);
			if (exp_unb < -5000) {
				bool step_away = (rnd == 3 && delta_sign > 0) ||
				                 (rnd == 2 && delta_sign < 0) ||
				                 (rnd == 1 && ((lx > 0.0L && delta_sign < 0) || (lx < 0.0L && delta_sign > 0)));
				res = step_away ? std::nextafterl(lx, (delta_sign > 0) ? INFINITY : -INFINITY) : lx;
			} else {
				long double x2 = lx * lx;
				long double delta = 0.0L;
				switch (op) {
					case 0x02: delta = lx * x2 * ((1.0L / 6.0L) + x2 * (1.0L / 120.0L)); break;
					case 0x06: delta = x2 * (-0.5L + lx * ((1.0L / 3.0L) + lx * (-0.25L + lx * 0.2L))); break;
					case 0x08: delta = x2 * (0.5L + lx * ((1.0L / 6.0L) + lx * ((1.0L / 24.0L) + lx * (1.0L / 120.0L)))); break;
					case 0x09: delta = lx * x2 * ((-1.0L / 3.0L) + x2 * (2.0L / 15.0L)); break;
					case 0x0A: delta = lx * x2 * ((-1.0L / 3.0L) + x2 * (1.0L / 5.0L)); break;
					case 0x0C: delta = lx * x2 * ((1.0L / 6.0L) + x2 * (3.0L / 40.0L)); break;
					case 0x0D: delta = lx * x2 * ((1.0L / 3.0L) + x2 * (1.0L / 5.0L)); break;
					case 0x0F: delta = lx * x2 * ((1.0L / 3.0L) + x2 * (2.0L / 15.0L)); break;
					default:   delta = lx * x2 * ((-1.0L / 6.0L) + x2 * (1.0L / 120.0L)); break;
				}
				volatile long double va = lx;
				volatile long double vb = delta;
				std::fesetround(host_rnd);
				volatile long double vr = va + vb;
				std::fesetround(FE_TONEAREST);
				res = vr;
			}
		} else if (man != 0 && op == 0x14u && ext80_is_near_one_lt_2m2(x)) {
			long double t = lx - 1.0L;
			if (std::fabsl(t) < std::ldexpl(1.0L, -16)) {
				handled_small = true;
				tiny_lost = true;
				long double delta = t * t * (-0.5L + t * ((1.0L / 3.0L) + t * (-0.25L + t * 0.2L)));
				volatile long double va = t;
				volatile long double vb = delta;
				std::fesetround(host_rnd);
				volatile long double vr = va + vb;
				std::fesetround(FE_TONEAREST);
				res = vr;
			}
		}

		if (!handled_small) {
			// Evaluate glibc libm in FE_TONEAREST (directed fesetround causes 2-9 ULP internal drift)
			std::fesetround(FE_TONEAREST);
			switch (op) {
				case 0x02: res = std::sinhl(lx); break;
				case 0x06: res = std::log1pl(lx); break;
				case 0x08: res = std::expm1l(lx); break;
				case 0x09: res = std::tanhl(lx); break;
				case 0x0A: res = std::atanl(lx); break;
				case 0x0C: res = std::asinl(lx); break;
				case 0x0D: res = std::atanhl(lx); break;
				case 0x0E: res = std::sinl(lx); break;
				case 0x0F: res = std::tanl(lx); break;
				case 0x10: res = std::expl(lx); break;
				case 0x11: res = std::exp2l(lx); break;
				case 0x12: res = std::powl(10.0L, lx); break;
				case 0x14: res = std::logl(lx); break;
				case 0x15: res = std::log10l(lx); break;
				case 0x16: res = std::log2l(lx); break;
				case 0x19: res = std::coshl(lx); break;
				case 0x1C: res = std::acosl(lx); break;
				case 0x1D: res = std::cosl(lx); break;
				default:
					if ((op & 0x78u) == 0x30u) {
						res = is_cos ? std::cosl(lx) : std::sinl(lx);
					}
					break;
			}
		}

		Ext80 ext = ld_to_ext80(res);
		if (ext.man == 0 && (ext.se & 0x7FFFu) == 0 && man != 0 &&
		    (op == 0x10u || op == 0x11u || op == 0x12u)) {
			// Exponential underflowed to +0.0 in 80-bit long double
			Ext80 r = round_ext80_to_fpcr(ext, fpcr, true, underflow_out, inexact_out);
			if (underflow_out) *underflow_out = true;
			if (inexact_out) *inexact_out = true;
			return r;
		}
		return round_ext80_to_fpcr(ext, fpcr, tiny_lost, underflow_out, inexact_out);
	}

	bool verify_arch_state_impl(uint8_t transcend_mask, const char *ctx, uint32_t pc_val,
	                            bool has_trans_info, uint8_t op, const Ext80 &src_x,
	                            int sin_reg, int cos_reg, uint8_t *oracle_bug_mask_out = nullptr) {
		ArchState dut_st, ref_st;
		if (!read_arch_state(dut_st, ref_st, pc_val)) return false;
		if (oracle_bug_mask_out) *oracle_bug_mask_out = 0;

		bool ok = true;
		if (dut_st.fpcr != ref_st.fpcr) {
			char buf[192];
			std::snprintf(buf, sizeof(buf), "[%s] FPCR mismatch: dut=$%08X ref=$%08X",
			              ctx, dut_st.fpcr, ref_st.fpcr);
			fail(buf);
			ok = false;
		}
		bool q72_trunc_active = has_trans_info && is_oracle_q72_trunc_case(op, src_x);
		// Huge-argument trig (|x| >= 2^65) exceeds finite 2/pi table precision on both REF (144b) and DUT (228b)
		bool huge_trig_active = has_trans_info && is_trig_op(op) &&
		                        ext80_is_huge_exp_ge_4040(src_x);
		bool near_pi2_trig_active = false;
		if (has_trans_info && is_trig_op(op) && !huge_trig_active && !q72_trunc_active &&
		    ext80_is_finite(src_x) && src_x.man != 0) {
			for (int i = 0; i < 8; i++) {
				if (((transcend_mask >> i) & 1u) && ext80_is_near_pi2_trig_res(op, dut_st.fp[i])) {
					near_pi2_trig_active = true;
					break;
				}
			}
		}
		bool ftanh_large_active = has_trans_info && (op == 0x09u) &&
		                          ext80_is_finite_abs_23_to_1e4(src_x);
		if (q72_trunc_active && ((dut_st.fpsr & 0x00000208u) != 0x00000208u)) {
			char buf[192];
			std::snprintf(buf, sizeof(buf),
			              "[%s] Small-arg transcendental op=$%02X missing EXC.INEX2/AEXC.INEX: dut_fpsr=$%08X",
			              ctx, op, dut_st.fpsr);
			fail(buf);
			ok = false;
		}
		bool q72_unfl_zero_active = false;
		Ext80 q72_math_res{};
		if (q72_trunc_active) {
			bool math_unfl = false, math_inex = false;
			q72_math_res = eval_trans_ld(op, src_x, false, dut_st.fpcr, &math_unfl, &math_inex);
			q72_unfl_zero_active = math_unfl && math_inex &&
			                       q72_math_res.man == 0 && (q72_math_res.se & 0x7FFFu) == 0;
		}
		bool is_q72_inex2_bug = q72_trunc_active &&
		                        ((dut_st.fpsr & 0x00000208u) == 0x00000208u) &&
		                        ((ref_st.fpsr & 0x00000200u) == 0u) &&
		                        ((ref_st.fpsr | 0x00000208u) == dut_st.fpsr);
		bool is_q72_unfl_zero_bug = false;
		if (q72_unfl_zero_active) {
			uint32_t exp_cc = ((q72_math_res.se & 0x8000u) ? 0x08000000u : 0u) | 0x04000000u;
			is_q72_unfl_zero_bug = ((dut_st.fpsr & 0x0F000000u) == exp_cc) &&
			                       ((dut_st.fpsr & 0x00000A28u) == 0x00000A28u) &&
			                       ((dut_st.fpsr & 0x00FFF5D7u) == (ref_st.fpsr & 0x00FFF5D7u));
		}
		bool trans_inex_oracle_cand = has_trans_info &&
		                              is_trans_genuinely_inexact(op, src_x) &&
		                              ((dut_st.fpsr & 0x00000208u) == 0x00000208u) &&
		                              ((ref_st.fpsr & 0x00000200u) == 0u) &&
		                              ((ref_st.fpsr | 0x00000208u) == dut_st.fpsr);
		bool sync_ref_fpsr_to_dut = is_q72_inex2_bug ||
		                            (is_q72_unfl_zero_bug && (dut_st.fpsr != ref_st.fpsr)) ||
		                            trans_inex_oracle_cand;
		if (huge_trig_active) {
			bool is_sin_cos = (op != 0x0Fu);
			bool dut_cc_ok = ((dut_st.fpsr & 0x03000000u) == 0u) &&
			                 (!is_sin_cos || ((dut_st.fpsr & 0x04000000u) == 0u));
			bool dut_inex_ok = ((dut_st.fpsr & 0x0000FF08u) == 0x00000208u);
			bool rest_match = ((dut_st.fpsr & 0x00FF00F7u) == (ref_st.fpsr & 0x00FF00F7u));
			if (!dut_cc_ok || !dut_inex_ok || !rest_match) {
				char buf[224];
				std::snprintf(buf, sizeof(buf),
				              "[%s] Huge-arg trig op=$%02X FPSR violation (exp>=0x4040): dut=$%08X ref=$%08X",
				              ctx, op, dut_st.fpsr, ref_st.fpsr);
				fail(buf);
				ok = false;
			} else if (dut_st.fpsr != ref_st.fpsr) {
				sync_ref_fpsr_to_dut = true;
			}
		} else if (near_pi2_trig_active) {
			bool dut_inex_ok = ((dut_st.fpsr & 0x00000208u) == 0x00000208u);
			bool cc_ok = true;
			if (sin_reg >= 0 && sin_reg < 8 && ext80_is_finite(dut_st.fp[sin_reg])) {
				uint32_t exp_cc = ((dut_st.fp[sin_reg].se & 0x8000u) ? 0x08000000u : 0u) |
				                  (dut_st.fp[sin_reg].man == 0 ? 0x04000000u : 0u);
				cc_ok = ((dut_st.fpsr & 0x0F000000u) == exp_cc);
			}
			bool rest_match = ((dut_st.fpsr & 0x00FFFDF7u) == (ref_st.fpsr & 0x00FFFDF7u));
			if (!dut_inex_ok || !cc_ok || !rest_match) {
				char buf[224];
				std::snprintf(buf, sizeof(buf),
				              "[%s] Near-pi/2 trig op=$%02X FPSR violation: dut=$%08X ref=$%08X",
				              ctx, op, dut_st.fpsr, ref_st.fpsr);
				fail(buf);
				ok = false;
			} else if (dut_st.fpsr != ref_st.fpsr) {
				sync_ref_fpsr_to_dut = true;
			}
		} else if (ftanh_large_active) {
			bool dut_inex_ok = ((dut_st.fpsr & 0x00000208u) == 0x00000208u);
			bool rest_match = ((dut_st.fpsr & 0x0FFFFDF7u) == (ref_st.fpsr & 0x0FFFFDF7u));
			if (!dut_inex_ok || !rest_match) {
				char buf[224];
				std::snprintf(buf, sizeof(buf),
				              "[%s] Large-arg FTANH FPSR violation: dut=$%08X ref=$%08X",
				              ctx, dut_st.fpsr, ref_st.fpsr);
				fail(buf);
				ok = false;
			} else if (dut_st.fpsr != ref_st.fpsr) {
				sync_ref_fpsr_to_dut = true;
			}
		} else if (dut_st.fpsr != ref_st.fpsr &&
		           !is_oracle_ovfl_no_inex2(dut_st.fpsr, ref_st.fpsr) &&
		           !is_q72_inex2_bug &&
		           !is_q72_unfl_zero_bug &&
		           !trans_inex_oracle_cand) {
			char buf[192];
			std::snprintf(buf, sizeof(buf), "[%s] FPSR mismatch: dut=$%08X ref=$%08X",
			              ctx, dut_st.fpsr, ref_st.fpsr);
			fail(buf);
			ok = false;
		}
		if (dut_st.fpiar != ref_st.fpiar) {
			char buf[192];
			std::snprintf(buf, sizeof(buf), "[%s] FPIAR mismatch: dut=$%08X ref=$%08X",
			              ctx, dut_st.fpiar, ref_st.fpiar);
			fail(buf);
			ok = false;
		}
		int prec = (dut_st.fpcr >> 6) & 3;
		uint64_t trans_max_ulp = (prec == 1) ? (1ull << 40) : (prec == 2) ? (1ull << 11) : 1ull;
		uint8_t bug_mask = 0;
		for (int i = 0; i < 8; i++) {
			if (huge_trig_active && ((transcend_mask >> i) & 1u)) {
				bool is_sin_cos = (op != 0x0Fu);
				bool finite_ok = is_sin_cos
					? (ext80_is_finite_and_le_one(dut_st.fp[i]) && dut_st.fp[i].man != 0)
					: ((dut_st.fp[i].se & 0x7FFFu) != 0x7FFFu);
				if (!finite_ok) {
					char buf[224];
					std::snprintf(buf, sizeof(buf),
					              "[%s] Huge-arg trig op=$%02X FP%d invalid result: dut=%04X_%016llX",
					              ctx, op, i,
					              dut_st.fp[i].se, static_cast<unsigned long long>(dut_st.fp[i].man));
					fail(buf);
					ok = false;
					continue;
				}
				if (dut_st.fp[i].se != ref_st.fp[i].se || dut_st.fp[i].man != ref_st.fp[i].man) {
					bug_mask |= static_cast<uint8_t>(1u << i);
				}
				continue;
			}
			if (ftanh_large_active && ((transcend_mask >> i) & 1u)) {
				Ext80 exp_val = expected_tanh_large(src_x, dut_st.fpcr);
				uint64_t ulp = 0;
				if (!ext80_equal_ulp(dut_st.fp[i], exp_val, 0, ulp)) {
					char buf[256];
					std::snprintf(buf, sizeof(buf),
					              "[%s] Large-arg FTANH FP%d mismatch: dut=%04X_%016llX exp=%04X_%016llX",
					              ctx, i,
					              dut_st.fp[i].se, static_cast<unsigned long long>(dut_st.fp[i].man),
					              exp_val.se, static_cast<unsigned long long>(exp_val.man));
					fail(buf);
					ok = false;
					continue;
				}
				if (dut_st.fp[i].se != ref_st.fp[i].se || dut_st.fp[i].man != ref_st.fp[i].man) {
					bug_mask |= static_cast<uint8_t>(1u << i);
				}
				continue;
			}
			uint64_t max_ulp = ((transcend_mask >> i) & 1u) ? trans_max_ulp : 0ull;
			uint64_t ulp = 0;
			if (!ext80_equal_ulp(dut_st.fp[i], ref_st.fp[i], max_ulp, ulp)) {
				if (near_pi2_trig_active && ((transcend_mask >> i) & 1u) &&
				    ext80_is_near_pi2_trig_res(op, dut_st.fp[i])) {
					bool is_cos = ((op & 0x78u) == 0x30u) && (i == cos_reg) && (cos_reg != sin_reg);
					Ext80 math_ref = eval_trans_ld(op, src_x, is_cos, dut_st.fpcr);
					uint64_t math_ulp = 0;
					if (ext80_equal_ulp(dut_st.fp[i], math_ref, trans_max_ulp + 1, math_ulp)) {
						bug_mask |= static_cast<uint8_t>(1u << i);
						continue;
					}
					char buf[320];
					std::snprintf(buf, sizeof(buf),
					              "[%s] FP%d mismatch vs C++ long double (near pi/2, max_ulp=%llu, got_ulp=%llu): "
					              "dut=%04X_%016llX math=%04X_%016llX ref=%04X_%016llX",
					              ctx, i,
					              static_cast<unsigned long long>(trans_max_ulp),
					              static_cast<unsigned long long>(math_ulp),
					              dut_st.fp[i].se, static_cast<unsigned long long>(dut_st.fp[i].man),
					              math_ref.se, static_cast<unsigned long long>(math_ref.man),
					              ref_st.fp[i].se, static_cast<unsigned long long>(ref_st.fp[i].man));
					fail(buf);
					ok = false;
					continue;
				}
				// Check Oracle #26 (rr_cnt=144 / fa_q72_shr truncation for small |x| < 2^-2, near-1.0 logs, or near-1.0 FACOS/FASIN)
				if (((transcend_mask >> i) & 1u) && q72_trunc_active) {
					bool is_cos = ((op & 0x78u) == 0x30u) && (i == cos_reg) && (cos_reg != sin_reg);
					Ext80 math_ref = eval_trans_ld(op, src_x, is_cos, dut_st.fpcr);
					uint64_t math_ulp = 0;
					if (ext80_equal_ulp(dut_st.fp[i], math_ref, max_ulp + 1, math_ulp)) {
						bug_mask |= static_cast<uint8_t>(1u << i);
						continue;
					}
					char buf[320];
					std::snprintf(buf, sizeof(buf),
					              "[%s] FP%d mismatch vs C++ long double (#26, max_ulp=%llu, got_ulp=%llu): "
					              "dut=%04X_%016llX math=%04X_%016llX ref=%04X_%016llX",
					              ctx, i,
					              static_cast<unsigned long long>(max_ulp),
					              static_cast<unsigned long long>(math_ulp),
					              dut_st.fp[i].se, static_cast<unsigned long long>(dut_st.fp[i].man),
					              math_ref.se, static_cast<unsigned long long>(math_ref.man),
					              ref_st.fp[i].se, static_cast<unsigned long long>(ref_st.fp[i].man));
					fail(buf);
					ok = false;
					continue;
				}
				if (((transcend_mask >> i) & 1u) && trans_inex_oracle_cand) {
					bool is_cos = ((op & 0x78u) == 0x30u) && (i == cos_reg) && (cos_reg != sin_reg);
					Ext80 math_ref = eval_trans_ld(op, src_x, is_cos, dut_st.fpcr);
					uint64_t math_ulp = 0;
					if (ext80_equal_ulp(dut_st.fp[i], math_ref, max_ulp + 1, math_ulp)) {
						bug_mask |= static_cast<uint8_t>(1u << i);
						continue;
					}
				}
				char buf[256];
				std::snprintf(buf, sizeof(buf),
				              "[%s] FP%d mismatch (max_ulp=%llu, got_ulp=%llu): "
				              "dut=%04X_%016llX ref=%04X_%016llX",
				              ctx, i,
				              static_cast<unsigned long long>(max_ulp),
				              static_cast<unsigned long long>(ulp),
				              dut_st.fp[i].se, static_cast<unsigned long long>(dut_st.fp[i].man),
				              ref_st.fp[i].se, static_cast<unsigned long long>(ref_st.fp[i].man));
				fail(buf);
				ok = false;
			}
		}
		if (oracle_bug_mask_out) *oracle_bug_mask_out = bug_mask;
		if (ok && sync_ref_fpsr_to_dut) {
			if (!set_cr_side(false, true, ref_st.fpcr, dut_st.fpsr, ref_st.fpiar, pc_val)) {
				return false;
			}
		}
		if (ok && bug_mask != 0) {
			uint8_t fmovem_mask = 0;
			for (int i = 0; i < 8; i++) {
				if ((bug_mask >> i) & 1u) {
					fmovem_mask |= static_cast<uint8_t>(1u << (7 - i));
				}
			}
			if (!load_fp_regs_side(false, true, fmovem_mask, dut_st.fp, pc_val)) {
				return false;
			}
		}
		return ok;
	}

	bool verify_arch_state(uint8_t transcend_mask, const char *ctx, uint32_t pc_val = 0x1000u) {
		return verify_arch_state_impl(transcend_mask, ctx, pc_val, false, 0, {}, -1, -1, nullptr);
	}

	bool verify_transcendental_state(uint8_t op, const Ext80 &src_x, uint8_t transcend_mask,
	                                 const char *ctx, uint32_t pc_val = 0x1000u,
	                                 int sin_reg = -1, int cos_reg = -1,
	                                 uint8_t *oracle_bug_mask_out = nullptr) {
		return verify_arch_state_impl(transcend_mask, ctx, pc_val, true, op, src_x,
		                              sin_reg, cos_reg, oracle_bug_mask_out);
	}

	// Load FP0..FP7 cleanly on one or both sides via FMOVEM.X
	bool load_fp_regs_side(bool dut_en, bool ref_en, uint8_t mask, const Ext80 vals[8],
	                       uint32_t pc_val = 0x1000u) {
		std::vector<uint32_t> words;
		for (int i = 0; i < 8; i++) {
			if (mask & (1u << (7 - i))) {
				words.push_back(static_cast<uint32_t>(vals[i].se) << 16);
				words.push_back(static_cast<uint32_t>(vals[i].man >> 32));
				words.push_back(static_cast<uint32_t>(vals[i].man & 0xFFFFFFFFu));
			}
		}
		uint16_t cmd = static_cast<uint16_t>((6u << 13) | (2u << 11) | mask);
		if (dut_en && ref_en) {
			DialogResult dr;
			return exec_cmd(cmd, words, 0, pc_val, dr);
		}
		ops_run++;
		if (!cir_wr16(CIR_COMMAND, cmd, dut_en, ref_en)) return false;
		uint16_t dr16 = 0, rr16 = 0;
		bool dpc = false, rpc = false;
		if (!poll_response(dut_en, ref_en, pc_val, dr16, rr16, dpc, rpc)) return false;
		uint16_t dm = 0, rm = 0;
		if (!cir_rd16(CIR_REGSELECT, dm, rm, dut_en, ref_en)) return false;
		for (uint32_t w : words) {
			if (!cir_wr32(CIR_OPERAND, w, dut_en, ref_en)) return false;
		}
		return poll_response(dut_en, ref_en, pc_val, dr16, rr16, dpc, rpc);
	}

	bool load_fp_regs(uint8_t mask, const Ext80 vals[8], uint32_t pc_val = 0x1000u) {
		return load_fp_regs_side(true, true, mask, vals, pc_val);
	}

	bool load_fp_reg(int idx, const Ext80 &v, uint32_t pc_val = 0x1000u) {
		Ext80 arr[8] = {};
		arr[idx] = v;
		return load_fp_regs(static_cast<uint8_t>(1u << (7 - idx)), arr, pc_val);
	}

	// Read raw FP0..FP7 without flushing/polling extra conditions (safe immediately after FSAVE)
	bool read_fp_regs_raw(ArchState &dut_st, ArchState &ref_st, uint32_t pc_val = 0x1000u) {
		DialogResult dr;
		uint16_t cmd_fp = static_cast<uint16_t>((7u << 13) | (2u << 11) | 0xFFu);
		if (!exec_cmd(cmd_fp, {}, 0, pc_val, dr)) return false;
		if (dr.dut_out.size() != 24 || dr.ref_out.size() != 24) {
			fail("FMOVEM.X raw read returned wrong word count");
			return false;
		}
		for (int i = 0; i < 8; i++) {
			dut_st.fp[i].se = static_cast<uint16_t>(dr.dut_out[i * 3] >> 16);
			dut_st.fp[i].man = (static_cast<uint64_t>(dr.dut_out[i * 3 + 1]) << 32) | dr.dut_out[i * 3 + 2];
			ref_st.fp[i].se = static_cast<uint16_t>(dr.ref_out[i * 3] >> 16);
			ref_st.fp[i].man = (static_cast<uint64_t>(dr.ref_out[i * 3 + 1]) << 32) | dr.ref_out[i * 3 + 2];
		}
		return true;
	}

	// Synchronize a single FP register after <=1 ULP transcendental check (aligns REF to DUT on #26)
	bool sync_fp_reg(int idx, bool prefer_dut, uint32_t pc_val = 0x1000u) {
		ArchState d_st, r_st;
		if (!read_arch_state(d_st, r_st, pc_val)) return false;
		if (d_st.fp[idx].se == r_st.fp[idx].se && d_st.fp[idx].man == r_st.fp[idx].man) return true;
		uint8_t mask = static_cast<uint8_t>(1u << (7 - idx));
		if (prefer_dut) return load_fp_regs_side(false, true, mask, d_st.fp, pc_val);
		return load_fp_regs_side(true, false, mask, r_st.fp, pc_val);
	}

	bool sync_fp_reg_to_ref(int idx, uint32_t pc_val = 0x1000u) {
		return sync_fp_reg(idx, false, pc_val);
	}

	bool set_fpcr_fpsr_fpiar(uint32_t fpcr, uint32_t fpsr, uint32_t fpiar, uint32_t pc_val = 0x1000u) {
		uint16_t cmd = static_cast<uint16_t>((4u << 13) | (CR_ALL << 10));
		DialogResult dr;
		return exec_cmd(cmd, {fpcr, fpsr, fpiar}, 0, pc_val, dr);
	}

	// Independent FSAVE on both DUT and REF (handles asymmetric $0100 Not Ready and $1F38 vs $1FD4 lengths)
	bool do_fsave(SavedFrame &dut_f, SavedFrame &ref_f) {
		dut_f = SavedFrame{};
		ref_f = SavedFrame{};

		bool dut_got = false;
		bool ref_got = false;
		for (int t = 0; t < 200; t++) {
			if (dut_got && ref_got) break;
			uint16_t df = 0, rf = 0;
			if (!cir_rd16(CIR_SAVE, df, rf, !dut_got, !ref_got)) return false;
			if (!dut_got && df != FMT_NOT_READY) {
				dut_f.fmt = df;
				dut_got = true;
			}
			if (!ref_got && rf != FMT_NOT_READY) {
				ref_f.fmt = rf;
				ref_got = true;
			}
		}
		if (!dut_got || !ref_got) {
			fail("CIR_SAVE stayed in $0100 Not Ready");
			return false;
		}

		auto frame_words = [&](uint16_t fmt, const char *who) -> int {
			if (fmt == FMT_NULL) return 0;
			if (fmt == FMT_IDLE_882) return 14;
			if (fmt == FMT_BUSY_882) return 53;
			char buf[128];
			std::snprintf(buf, sizeof(buf), "%s FSAVE returned invalid format $%04X", who, fmt);
			fail(buf);
			return -1;
		};

		int dw = frame_words(dut_f.fmt, "DUT");
		int rw = frame_words(ref_f.fmt, "REF");
		if (dw < 0 || rw < 0) return false;

		int max_w = std::max(dw, rw);
		for (int i = 0; i < max_w; i++) {
			bool d_en = (i < dw);
			bool r_en = (i < rw);
			uint32_t dv = 0, rv = 0;
			if (!cir_rd32(CIR_OPERAND, dv, rv, d_en, r_en)) return false;
			if (d_en) dut_f.words.push_back(dv);
			if (r_en) ref_f.words.push_back(rv);
		}
		return true;
	}

	// Independent FRESTORE on both DUT and REF
	bool do_frestore(const SavedFrame &dut_f, const SavedFrame &ref_f, bool expect_err = false) {
		if (!cir_wr16(CIR_RESTORE, dut_f.fmt, true, false)) return false;
		if (!cir_wr16(CIR_RESTORE, ref_f.fmt, false, true)) return false;

		uint16_t dr = 0, rr = 0;
		if (!cir_rd16(CIR_RESTORE, dr, rr, true, true)) return false;
		if (expect_err) {
			if (dr != FMT_ERR || rr != FMT_ERR) {
				char buf[160];
				std::snprintf(buf, sizeof(buf),
				              "Expected Format Error ($0200), got dut=$%04X ref=$%04X", dr, rr);
				fail(buf);
				return false;
			}
			return true;
		}
		if (dr != dut_f.fmt || rr != ref_f.fmt) {
			char buf[160];
			std::snprintf(buf, sizeof(buf),
			              "FRESTORE ack mismatch: dut=$%04X (exp $%04X), ref=$%04X (exp $%04X)",
			              dr, dut_f.fmt, rr, ref_f.fmt);
			fail(buf);
			return false;
		}

		// Write words in reverse order (words[N-1..0]) matching MC68030 FSAVE -(An) / FRESTORE (An)+
		size_t dw = dut_f.words.size();
		size_t rw = ref_f.words.size();
		size_t max_w = std::max(dw, rw);
		for (size_t i = 0; i < max_w; i++) {
			bool d_en = (i < dw);
			bool r_en = (i < rw);
			uint32_t d_word = d_en ? dut_f.words[dw - 1 - i] : 0u;
			uint32_t r_word = r_en ? ref_f.words[rw - 1 - i] : 0u;
			if (d_en && r_en && d_word == r_word) {
				if (!cir_wr32(CIR_OPERAND, d_word, true, true)) return false;
			} else {
				if (d_en && !cir_wr32(CIR_OPERAND, d_word, true, false)) return false;
				if (r_en && !cir_wr32(CIR_OPERAND, r_word, false, true)) return false;
			}
		}
		return true;
	}
};

// Operand encoding helpers
std::vector<uint32_t> encode_ext80(const Ext80 &x) {
	return {
		static_cast<uint32_t>(x.se) << 16,
		static_cast<uint32_t>(x.man >> 32),
		static_cast<uint32_t>(x.man & 0xFFFFFFFFu)
	};
}

std::vector<uint32_t> encode_f64(uint64_t bits) {
	return {
		static_cast<uint32_t>(bits >> 32),
		static_cast<uint32_t>(bits & 0xFFFFFFFFu)
	};
}

std::vector<uint32_t> encode_packed(uint8_t s_m, uint8_t s_e, uint8_t flags,
                                    uint16_t exp3bcd, uint8_t int_dig, uint64_t frac16bcd) {
	uint32_t w0 = (static_cast<uint32_t>(s_m & 1) << 31) |
	              (static_cast<uint32_t>(s_e & 1) << 30) |
	              (static_cast<uint32_t>(flags & 3) << 28) |
	              (static_cast<uint32_t>(exp3bcd & 0xFFFu) << 16) |
	              (static_cast<uint32_t>(int_dig & 0xFu));
	return {w0, static_cast<uint32_t>(frac16bcd >> 32), static_cast<uint32_t>(frac16bcd & 0xFFFFFFFFu)};
}

// Verify FMOVE.P store against exact MC68881UM/AD §3.6.3 math whenever DUT and REF disagree or REF returns 0 for k <= 0
bool verify_fmove_p_store(LockstepHarness &h, int src_reg, int k_raw, uint32_t pc_val,
                          const DialogResult &dr, const char *ctx,
                          const Ext80 *known_src = nullptr, const uint32_t *known_fpcr = nullptr) {
	if (dr.took_exc) return true;
	int k = static_cast<int>(static_cast<int8_t>((k_raw & 0x7F) << 1) >> 1);
	bool ref_is_zero = (dr.ref_out.size() == 3) &&
	                   ((dr.ref_out[0] & 0x7FFFFFFFu) == 0u) &&
	                   (dr.ref_out[1] == 0u) && (dr.ref_out[2] == 0u);
	if (dr.dut_out == dr.ref_out && !(k <= 0 && ref_is_zero)) {
		return true;
	}

	Ext80 src_val{};
	uint32_t fpcr = 0;
	if (known_src != nullptr && known_fpcr != nullptr) {
		src_val = *known_src;
		fpcr = *known_fpcr;
	} else {
		ArchState d_st, r_st;
		uint32_t d_fpcr = 0, d_fpsr = 0, d_fpiar = 0;
		uint32_t r_fpcr = 0, r_fpsr = 0, r_fpiar = 0;
		if (!h.read_cr_raw_side(true, true, d_fpcr, d_fpsr, d_fpiar,
		                        r_fpcr, r_fpsr, r_fpiar, pc_val)) {
			return false;
		}
		if (!h.read_fp_regs_raw_side(true, true, d_st, r_st, pc_val)) {
			return false;
		}
		src_val = r_st.fp[src_reg];
		fpcr = r_fpcr;
	}

	PackedExactResult exp = compute_exact_fmove_p(src_val, k_raw, fpcr);
	if (dr.dut_out == exp.words) {
		return true;
	}

	int rnd = (fpcr >> 4) & 3;
	char buf[288];
	std::snprintf(buf, sizeof(buf),
	              "[%s] FMOVE.P k=%d rnd=%d mismatch (src=%04X_%016llX inex=%d operr=%d): "
	              "dut=[%08X %08X %08X] exp=[%08X %08X %08X] ref=[%08X %08X %08X]",
	              ctx, k, rnd, src_val.se, static_cast<unsigned long long>(src_val.man),
	              exp.inexact ? 1 : 0, exp.operr ? 1 : 0,
	              dr.dut_out.size() > 0 ? dr.dut_out[0] : 0u,
	              dr.dut_out.size() > 1 ? dr.dut_out[1] : 0u,
	              dr.dut_out.size() > 2 ? dr.dut_out[2] : 0u,
	              exp.words[0], exp.words[1], exp.words[2],
	              dr.ref_out.size() > 0 ? dr.ref_out[0] : 0u,
	              dr.ref_out.size() > 1 ? dr.ref_out[1] : 0u,
	              dr.ref_out.size() > 2 ? dr.ref_out[2] : 0u);
	h.fail(buf);
	return false;
}

uint32_t f32_bits(float f) {
	uint32_t u = 0;
	std::memcpy(&u, &f, 4);
	return u;
}

uint64_t f64_bits(double d) {
	uint64_t u = 0;
	std::memcpy(&u, &d, 8);
	return u;
}

// Corner-case 80-bit extended test corpus
std::vector<Ext80> build_corner_ext80() {
	return {
		{0x0000, 0x0000000000000000ull}, // +0.0
		{0x8000, 0x0000000000000000ull}, // -0.0
		{0x3FFF, 0x8000000000000000ull}, // +1.0
		{0xBFFF, 0x8000000000000000ull}, // -1.0
		{0x4000, 0x8000000000000000ull}, // +2.0
		{0x3FFE, 0x8000000000000000ull}, // +0.5
		{0xBFFE, 0x8000000000000000ull}, // -0.5
		{0x3FFF, 0xC90FDAA22168C235ull}, // pi/2
		{0x4000, 0xC90FDAA22168C235ull}, // pi
		{0x4001, 0xC90FDAA22168C235ull}, // 2*pi
		{0x3FFE, 0xB17217F7D1CF79ACull}, // ln(2)
		{0x3FFF, 0x8000000000000001ull}, // 1.0 + 1 ULP
		{0x3FFE, 0xFFFFFFFFFFFFFFFFull}, // 1.0 - 0.5 ULP
		{0x4000, 0xFFFFFFFFFFFFFFFFull}, // 4.0 - eps
		{0x7FFE, 0xFFFFFFFFFFFFFFFFull}, // +max normal
		{0xFFFE, 0xFFFFFFFFFFFFFFFFull}, // -max normal
		{0x0001, 0x8000000000000000ull}, // +min normal
		{0x8001, 0x8000000000000000ull}, // -min normal
		{0x0000, 0x4000000000000000ull}, // +subnormal
		{0x8000, 0x0000000000000001ull}, // -min subnormal
		{0x3FFF, 0x4000000000000000ull}, // unnormal (exp=3FFF, j=0, m=1.0 -> 0.5)
		{0x4002, 0x0000000000000000ull}, // pseudo-zero (exp!=0, man==0)
		{0x7FFF, 0x8000000000000000ull}, // +Inf (j=1)
		{0xFFFF, 0x8000000000000000ull}, // -Inf (j=1)
		{0x7FFF, 0x0000000000000000ull}, // +Inf (j=0)
		{0x7FFF, 0xFFFFFFFFFFFFFFFFull}, // +QNaN
		{0xFFFF, 0xC000000000001234ull}, // -QNaN with payload
		{0x7FFF, 0x8000000000000001ull}, // +SNaN (bit 62 = 0)
		{0xFFFF, 0x3FFFFFFFFFFFFFFFull}, // -SNaN (bit 62 = 0, j=0)
		ld_to_ext80(0.6L),
		ld_to_ext80(-0.6L),
		ld_to_ext80(3.7L),
		ld_to_ext80(17.5L),
		ld_to_ext80(3.0L),
		ld_to_ext80(1000.0L),
		ld_to_ext80(1e-12L),
		ld_to_ext80(1e+12L),
	};
}

Ext80 random_ext80(XorShift64 &rng) {
	int kind = rng.range(0, 19);
	if (kind < 6) {
		auto c = build_corner_ext80();
		return c[rng.range(0, static_cast<int>(c.size()) - 1)];
	}
	uint16_t sign = (rng.u32() & 1u) ? 0x8000u : 0x0000u;
	if (kind < 14) {
		// Moderate normalized exponents for interesting arithmetic/transcendental range
		uint16_t exp = static_cast<uint16_t>(rng.range(16350, 16420));
		uint64_t man = 0x8000000000000000ull | (rng.next() & 0x7FFFFFFFFFFFFFFFull);
		return {static_cast<uint16_t>(sign | exp), man};
	}
	if (kind < 17) {
		// Wide normal exponents
		uint16_t exp = static_cast<uint16_t>(rng.range(1, 0x7FFE));
		uint64_t man = 0x8000000000000000ull | (rng.next() & 0x7FFFFFFFFFFFFFFFull);
		return {static_cast<uint16_t>(sign | exp), man};
	}
	if (kind == 17) {
		// Subnormal
		uint64_t man = (rng.next() & 0x7FFFFFFFFFFFFFFFull) | 1ull;
		return {sign, man};
	}
	if (kind == 18) {
		// Unnormal
		uint16_t exp = static_cast<uint16_t>(rng.range(1, 0x7FFE));
		uint64_t man = rng.next() & 0x7FFFFFFFFFFFFFFFull;
		return {static_cast<uint16_t>(sign | exp), man};
	}
	// NaN / Inf
	uint16_t exp = 0x7FFFu;
	uint64_t man = (rng.u32() & 1u) ? 0x8000000000000000ull : (rng.next() | 1ull);
	return {static_cast<uint16_t>(sign | exp), man};
}

std::vector<uint32_t> random_mem_operand(XorShift64 &rng, int fmt) {
	switch (fmt) {
		case FMT_B: {
			static const uint8_t corners[] = {0x00, 0x01, 0x7F, 0x80, 0xFF};
			uint8_t b = (rng.range(0, 3) == 0) ? corners[rng.range(0, 4)] : static_cast<uint8_t>(rng.u32());
			return {static_cast<uint32_t>(b) << 24};
		}
		case FMT_W: {
			static const uint16_t corners[] = {0x0000, 0x0001, 0x7FFF, 0x8000, 0xFFFF};
			uint16_t w = (rng.range(0, 3) == 0) ? corners[rng.range(0, 4)] : static_cast<uint16_t>(rng.u32());
			return {static_cast<uint32_t>(w) << 16};
		}
		case FMT_L: {
			static const uint32_t corners[] = {0, 1, 0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFFu};
			uint32_t l = (rng.range(0, 3) == 0) ? corners[rng.range(0, 4)] : rng.u32();
			return {l};
		}
		case FMT_S: {
			static const uint32_t corners[] = {
				0x00000000u, 0x80000000u, 0x00000001u, 0x00400000u,
				0x3F800000u, 0xBF800000u, 0x7F7FFFFFu, 0x7F800000u,
				0xFF800000u, 0x7FC00001u, 0x7F800001u
			};
			if (rng.range(0, 3) == 0) return {corners[rng.range(0, 10)]};
			uint32_t s = (rng.u32() & 1u ? 0x80000000u : 0u) |
			             (static_cast<uint32_t>(rng.range(0, 255)) << 23) |
			             (rng.u32() & 0x7FFFFFu);
			return {s};
		}
		case FMT_D: {
			static const uint64_t corners[] = {
				0x0000000000000000ull, 0x8000000000000000ull,
				0x0000000000000001ull, 0x0008000000000000ull,
				0x3FF0000000000000ull, 0xBFF0000000000000ull,
				0x7FEFFFFFFFFFFFFFull, 0x7FF0000000000000ull,
				0xFFF0000000000000ull, 0x7FF8000000000001ull,
				0x7FF0000000000001ull
			};
			if (rng.range(0, 3) == 0) return encode_f64(corners[rng.range(0, 10)]);
			uint64_t d = ((rng.next() & 1ull) << 63) |
			             (static_cast<uint64_t>(rng.range(0, 2047)) << 52) |
			             (rng.next() & 0x000FFFFFFFFFFFFFull);
			return encode_f64(d);
		}
		case FMT_P: {
			int pkind = rng.range(0, 9);
			if (pkind == 0) return encode_packed(0, 0, 0, 0, 0, 0);               // +0
			if (pkind == 1) return encode_packed(1, 0, 0, 0, 0, 0);               // -0
			if (pkind == 2) return encode_packed(0, 0, 3, 0xFFF, 0, 0);           // +Inf
			if (pkind == 3) return encode_packed(0, 0, 3, 0xFFF, 0, 0xC000000000000000ull); // QNaN
			if (pkind == 4) return encode_packed(0, 0, 3, 0xFFF, 0, 0x8000000000000001ull); // SNaN
			auto bcd_dig = [&]() -> uint8_t { return static_cast<uint8_t>(rng.range(0, 9)); };
			uint16_t exp3 = static_cast<uint16_t>((bcd_dig() << 8) | (bcd_dig() << 4) | bcd_dig());
			uint64_t frac = 0;
			for (int d = 0; d < 16; d++) frac = (frac << 4) | bcd_dig();
			return encode_packed(rng.u32() & 1u, rng.u32() & 1u, 0, exp3, bcd_dig(), frac);
		}
		case FMT_X:
		default:
			return encode_ext80(random_ext80(rng));
	}
}

// ============================================================================
// Suite 1: Reset, Null/Idle/Busy FSAVE & FRESTORE, Format Errors, Mid-Op Preemption
// ============================================================================
void run_suite1_fsave_frestore(LockstepHarness &h) {
	std::printf("[Suite 1] FSAVE/FRESTORE Null ($0000), Idle ($1F38), Busy ($1FD4), Format Error & Preemption...\n");
	h.hw_reset();

	// 1) Post-reset FSAVE -> Null ($0000)
	SavedFrame df, rf;
	h.do_fsave(df, rf);
	if (df.fmt != FMT_NULL || rf.fmt != FMT_NULL) {
		h.fail("Post-reset FSAVE did not return FMT_NULL ($0000)");
	}

	// 2) FNOP -> FSAVE Idle ($1F38, 14 longwords) -> FRESTORE
	DialogResult dr;
	h.sync_deferred(0x1000u, dr);
	h.do_fsave(df, rf);
	if (df.fmt != FMT_IDLE_882 || rf.fmt != FMT_IDLE_882 || df.words.size() != 14 || rf.words.size() != 14) {
		h.fail("Post-FNOP FSAVE did not return FMT_IDLE_882 ($1F38, 14 longwords)");
	}
	h.do_frestore(df, rf);

	// 3) Load FP0=pi, set FPCR/FPSR/FPIAR, then FRESTORE Null ($0000) -> full reset
	h.set_fpcr_fpsr_fpiar(0x00000050u, 0x08000000u, 0x12345678u);
	h.exec_cmd(0x5C00u, {}, 0, 0x1010u, dr); // FMOVECR #0, FP0
	SavedFrame null_f{FMT_NULL, {}, false, {}, 0};
	h.do_frestore(null_f, null_f);
	h.do_fsave(df, rf);
	if (df.fmt != FMT_NULL || rf.fmt != FMT_NULL) {
		h.fail("FRESTORE Null did not reset FPU to Null state");
	}
	h.verify_arch_state(0, "After FRESTORE Null");

	// 4) Invalid FRESTORE format words -> FMT_ERR ($0200)
	const uint16_t bad_fmts[] = {0x1F18u, 0x1FB4u, 0x9900u, 0x1F00u};
	for (uint16_t bf : bad_fmts) {
		SavedFrame bad{bf, {}, false, {}, 0};
		h.do_frestore(bad, bad, true);
	}
	// Busy frame with invalid magic word at slot 40 (ascending index 40 = descending index 52 - 40)
	{
		SavedFrame bad_busy{FMT_BUSY_882, std::vector<uint32_t>(53, 0), false, {}, 0};
		bad_busy.words[52 - 40] = 0xDEADBEEFu;
		h.do_frestore(bad_busy, bad_busy, false);
	}
	h.do_frestore(null_f, null_f);

	// 5) Mid-instruction preemption sweep across cycle offsets & long transcendentals/arithmetic
	const uint8_t long_ops[] = {
		0x0E, // FSIN
		0x1D, // FCOS
		0x0F, // FTAN
		0x32, // FSINCOS FP0 -> FP2:FP0
		0x10, // FETOX
		0x14, // FLOGN
		0x0A, // FATAN
		0x02, // FSINH
		0x1C, // FACOS
		0x21, // FMOD
		0x25, // FREM
		0x20, // FDIV
		0x04  // FSQRT
	};
	const int offsets[] = {0, 1, 2, 3, 5, 8, 12, 20, 35, 50, 75, 100};

	for (uint8_t op : long_ops) {
		for (int k : offsets) {
			h.do_frestore(null_f, null_f);
			Ext80 init_regs[8] = {};
			init_regs[0] = ld_to_ext80(0.65L);
			init_regs[1] = ld_to_ext80(3.7L);
			init_regs[2] = ld_to_ext80(17.5L);
			init_regs[3] = ld_to_ext80(3.0L);
			init_regs[4] = ld_to_ext80(2.5L);
			h.load_fp_regs(0xF8u, init_regs);

			// Issue op: src=FP0 (or FP1 for FMOD/FREM/FDIV -> dst=FP2), dst=FP5 (or FP2:FP5 for FSINCOS)
			uint16_t cmd = 0;
			int src_fp = (op == 0x21 || op == 0x25 || op == 0x20) ? 1 : 0;
			int dst_fp = 5;
			if (op == 0x32) {
				cmd = static_cast<uint16_t>((src_fp << 10) | (dst_fp << 7) | 0x32u); // FSINCOS FP0 -> FP2:FP5
			} else {
				cmd = static_cast<uint16_t>((src_fp << 10) | (dst_fp << 7) | op);
			}

			// Launch CIR_COMMAND without polling to completion
			h.ops_run++;
			h.cir_wr16(CIR_COMMAND, cmd, true, true);
			if (k > 0) {
				uint16_t dr16 = 0, rr16 = 0;
				if (h.cir_rd16(CIR_RESPONSE, dr16, rr16, true, true)) {
					bool wr_d = (dr16 & 0x4000u) != 0;
					bool wr_r = (rr16 & 0x4000u) != 0;
					if (wr_d || wr_r) h.cir_wr32(CIR_INSTADDR, 0x3000u, wr_d, wr_r);
				}
			}
			for (int c = 0; c < k; c++) h.step_clk40();

			// Preempt via FSAVE, then save each side's FPCR/FPSR/FPIAR + FP0..FP7 (MC68881UM §6.4.2)
			SavedFrame sd, sr;
			h.do_fsave(sd, sr);
			ArchState pre_d, pre_r;
			h.read_cr_raw_side(true, true, pre_d.fpcr, pre_d.fpsr, pre_d.fpiar,
			                   pre_r.fpcr, pre_r.fpsr, pre_r.fpiar, 0x2000u);
			h.read_fp_regs_raw_side(true, true, pre_d, pre_r, 0x2000u);

			// Clobber FPU completely
			h.do_frestore(null_f, null_f);
			h.exec_cmd(0x5C00u, {}, 0, 0x2000u, dr); // FMOVECR pi -> FP0
			h.set_fpcr_fpsr_fpiar(0x00000030u, 0x04000000u, 0xAAAAAAAAu);

			// Restore Task A's FPCR/FPSR/FPIAR + FP0..FP7 + FRESTORE saved state frame
			h.do_frestore(null_f, null_f);
			h.set_cr_side(true, false, pre_d.fpcr, pre_d.fpsr, pre_d.fpiar, 0x2100u);
			h.set_cr_side(false, true, pre_r.fpcr, pre_r.fpsr, pre_r.fpiar, 0x2100u);
			h.load_fp_regs_side(true, false, 0xFFu, pre_d.fp, 0x2100u);
			h.load_fp_regs_side(false, true, 0xFFu, pre_r.fp, 0x2100u);
			h.do_frestore(sd, sr);

			// Advance/finish DUT and REF symmetrically cycle-by-cycle until both complete
			DialogResult dr_d, dr_r;
			h.finish_both_sides(0x3000u, dr_d, dr_r);

			bool is_trans = (op != 0x21 && op != 0x25 && op != 0x20 && op != 0x04);
			uint8_t ulp_mask = is_trans ? ((op == 0x32) ? ((1u << 2) | (1u << 5)) : (1u << 5)) : 0u;
			char ctx[64];
			std::snprintf(ctx, sizeof(ctx), "Preempt op=$%02X k=%d", op, k);
			h.verify_arch_state(ulp_mask, ctx);
		}
	}

	// 6) Mid-operand transfer FSAVE ($1FD4) -> clobber -> FRESTORE -> finish remaining operand words
	for (int split = 1; split <= 2; split++) {
		h.do_frestore(null_f, null_f);
		h.load_fp_reg(0, ld_to_ext80(10.0L));
		// Start FADD.X <ea>, FP0 (cmd = 0x4822)
		h.ops_run++;
		h.cir_wr16(CIR_COMMAND, 0x4822u, true, true);
		uint16_t dr16 = 0, rr16 = 0;
		bool dpc = false, rpc = false;
		h.poll_response(true, true, 0x4000u, dr16, rr16, dpc, rpc);
		auto op25 = encode_ext80(ld_to_ext80(2.5L));
		for (int w = 0; w < split; w++) {
			h.cir_wr32(CIR_OPERAND, op25[w], true, true);
		}

		SavedFrame sd, sr;
		h.do_fsave(sd, sr);
		if (sd.fmt != FMT_BUSY_882 || sr.fmt != FMT_BUSY_882) {
			h.fail("Mid-operand FSAVE did not return $1FD4 Busy frame");
		}
		ArchState pre_d, pre_r;
		h.read_cr_raw_side(true, true, pre_d.fpcr, pre_d.fpsr, pre_d.fpiar,
		                   pre_r.fpcr, pre_r.fpsr, pre_r.fpiar, 0x2000u);

		h.do_frestore(null_f, null_f);
		h.exec_cmd(0x5C33u, {}, 0, 0x4010u, dr); // Clobber FP0=10.0 (same as Task A restore)
		h.sync_deferred(0x4010u, dr);           // Wait for CA=0 FMOVECR before FRESTORE aborts it
		h.set_cr_side(true, false, pre_d.fpcr, pre_d.fpsr, pre_d.fpiar, 0x2100u);
		h.set_cr_side(false, true, pre_r.fpcr, pre_r.fpsr, pre_r.fpiar, 0x2100u);
		h.do_frestore(sd, sr);
		for (int w = split; w < 3; w++) {
			h.cir_wr32(CIR_OPERAND, op25[w], true, true);
		}
		h.verify_arch_state(0, "Mid-operand FSAVE/FRESTORE resume");
	}
}

// ============================================================================
// Suite 2: Corner Values, Formats (.B/.W/.L/.S/.D/.X/.P), Rounding, Trap Suppression
// ============================================================================
void run_suite2_corners_and_formats(LockstepHarness &h) {
	std::printf("[Suite 2] Corner values, all formats (.B/.W/.L/.S/.D/.X/.P), 4 RND x 3 PREC, trap suppression...\n");
	h.hw_reset();
	SavedFrame null_f{FMT_NULL, {}, false, {}, 0};
	DialogResult dr;

	const auto corners = build_corner_ext80();
	const uint8_t arith_ops[] = {
		0x00, 0x01, 0x03, 0x04, 0x18, 0x1A, 0x1E, 0x1F,
		0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x38, 0x3A
	};

	// Sweep 4 rounding modes x 3 precisions across corner operands on key arithmetic ops
	for (int prec = 0; prec < 3; prec++) {
		for (int rnd = 0; rnd < 4; rnd++) {
			uint32_t fpcr = static_cast<uint32_t>((prec << 6) | (rnd << 4));
			h.set_fpcr_fpsr_fpiar(fpcr, 0, 0);
			for (size_t i = 0; i < corners.size(); i += 3) {
				h.load_fp_reg(0, corners[i]);
				h.load_fp_reg(1, corners[(i + 5) % corners.size()]);
				for (uint8_t op : arith_ops) {
					uint16_t cmd = static_cast<uint16_t>((0u << 10) | (1u << 7) | op);
					h.exec_cmd(cmd, {}, 0, 0x2000u, dr);
				}
				char ctx[64];
				std::snprintf(ctx, sizeof(ctx), "Prec=%d Rnd=%d idx=%zu", prec, rnd, i);
				h.verify_arch_state(0, ctx);
			}
		}
	}

	// Store FP0 -> <ea> across all formats (.L, .S, .X, .P static k, .W, .D, .B, .P dynamic k)
	h.set_fpcr_fpsr_fpiar(0, 0, 0);
	const int fmts[] = {FMT_L, FMT_S, FMT_X, FMT_P, FMT_W, FMT_D, FMT_B, FMT_PDYN};
	const int k_vals[] = {-64, -17, -1, 0, 1, 5, 17, 18, 63};
	for (size_t i = 0; i < corners.size(); i += 2) {
		for (int fmt : fmts) {
			h.load_fp_reg(0, corners[i]);
			if (fmt == FMT_P || fmt == FMT_PDYN) {
				uint32_t fpcr_zero = 0;
				for (int k : k_vals) {
					uint16_t cmd = (fmt == FMT_P)
						? static_cast<uint16_t>((3u << 13) | (FMT_P << 10) | (0u << 7) | (k & 0x7F))
						: static_cast<uint16_t>((3u << 13) | (FMT_PDYN << 10) | (0u << 7) | (3u << 4));
					h.exec_cmd(cmd, {}, static_cast<uint32_t>(k), 0x3000u, dr);
					verify_fmove_p_store(h, 0, k, 0x3000u, dr, "FMOVE.P store sweep",
					                     &corners[i], &fpcr_zero);
					h.sync_oracle_fmove_p_inex(0, k, 0x3000u, &corners[i], &fpcr_zero, &dr.dut_out);
				}
			} else {
				uint16_t cmd = static_cast<uint16_t>((3u << 13) | (fmt << 10) | (0u << 7));
				h.exec_cmd(cmd, {}, 0, 0x3000u, dr);
				if (!dr.took_exc && dr.dut_out != dr.ref_out) {
					char buf[96];
					std::snprintf(buf, sizeof(buf), "FMOVE store fmt=%d output mismatch", fmt);
					h.fail(buf);
				}
			}
		}
		h.verify_arch_state(0, "FMOVE store sweep");
	}

	// Sub-quantum FMOVE.P rounding sweep (k <= 0, 0 < |x| < 10^k) across RN/RZ/RM/RP
	{
		const Ext80 sub_vals[] = {
			{0x3FFE, 0x8000000000000000ull}, // +0.5
			{0xBFFE, 0x8000000000000000ull}, // -0.5
			ld_to_ext80(-0.6L),
			{0x3FFE, 0xFFFFFFFFFFFFFFFFull}, // 1.0 - 2^-64
			ld_to_ext80(0.1L),
			ld_to_ext80(0.06L),
			ld_to_ext80(-0.04L),
		};
		const int sub_ks[] = {0, -1};
		for (int rnd = 0; rnd < 4; rnd++) {
			uint32_t fpcr = static_cast<uint32_t>(rnd << 4);
			h.set_fpcr_fpsr_fpiar(fpcr, 0, 0);
			for (const Ext80 &sv : sub_vals) {
				h.load_fp_reg(0, sv);
				for (int k : sub_ks) {
					for (int fmt : {FMT_P, FMT_PDYN}) {
						uint16_t cmd = (fmt == FMT_P)
							? static_cast<uint16_t>((3u << 13) | (FMT_P << 10) | (0u << 7) | (k & 0x7F))
							: static_cast<uint16_t>((3u << 13) | (FMT_PDYN << 10) | (0u << 7) | (3u << 4));
						h.exec_cmd(cmd, {}, static_cast<uint32_t>(k), 0x3100u, dr);
						verify_fmove_p_store(h, 0, k, 0x3100u, dr, "FMOVE.P sub-quantum RND",
						                     &sv, &fpcr);
						h.sync_oracle_fmove_p_inex(0, k, 0x3100u, &sv, &fpcr, &dr.dut_out);
					}
				}
			}
			h.verify_arch_state(0, "FMOVE.P sub-quantum RND");
		}
	}

	// Exact integer & extreme-exponent FMOVE.P regression (oracle 10^k divider off-by-1 / spurious INEX1)
	{
		struct FmovePExactCase {
			Ext80 val;
			uint32_t fpcr;
			uint32_t pre_fpsr;
			bool dyn;
			int k;
		};
		const FmovePExactCase exact_cases[] = {
			{{0xC00Eu, 0x8000000000000000ull}, 0x00000030u, 0x08C00088u, false, 13},  // -32768, k=+13
			{{0xC00Du, 0x9614000000000000ull}, 0x0000E9B0u, 0x00010088u, true,  7},   // -19210, dyn k=+7, INEX1 trap en
			{{0x4002u, 0xC000000000000000ull}, 0x0000D7A0u, 0x080000C8u, true,  -10}, // +12, dyn k=-10, INEX1+2 trap en
			{{0xC00Du, 0xAD2C000000000000ull}, 0x00000000u, 0x09A00088u, true,  -3},  // -22166, dyn k=-3, traps dis
			{{0x7FFEu, 0xFFFFFFFFFFFFFFFFull}, 0x00000000u, 0x00000000u, false, 17},  // +max normal, k=+17
			{{0x8001u, 0x8000000000000000ull}, 0x00000020u, 0x00000000u, false, 5},   // -min normal, k=+5
		};
		for (const auto &tc : exact_cases) {
			h.set_fpcr_fpsr_fpiar(tc.fpcr, tc.pre_fpsr, 0);
			h.load_fp_reg(3, tc.val);
			uint16_t cmd = tc.dyn
				? static_cast<uint16_t>((3u << 13) | (FMT_PDYN << 10) | (3u << 7) | (2u << 4))
				: static_cast<uint16_t>((3u << 13) | (FMT_P << 10) | (3u << 7) | (tc.k & 0x7F));
			h.exec_cmd(cmd, {}, static_cast<uint32_t>(tc.k), 0x3200u, dr);
			verify_fmove_p_store(h, 3, tc.k, 0x3200u, dr, "FMOVE.P exact regression",
			                     &tc.val, &tc.fpcr);
			h.sync_oracle_fmove_p_inex(3, tc.k, 0x3200u, &tc.val, &tc.fpcr, &dr.dut_out);
			h.verify_arch_state(0, "FMOVE.P exact regression");
		}
	}

	// Trap suppression tests: enabled SNAN / OPERR / DZ must NOT clobber FPn, enabled OVFL/UNFL/INEX2 DO write FPn
	const uint16_t exc_masks[] = {0x4000u, 0x2000u, 0x0400u, 0x1000u, 0x0800u, 0x0200u, 0xFF00u};
	for (uint16_t emask : exc_masks) {
		h.do_frestore(null_f, null_f);
		h.set_fpcr_fpsr_fpiar(emask, 0, 0);
		Ext80 sentinel = ld_to_ext80(42.5L);
		h.load_fp_reg(2, sentinel);
		// Trigger DZ: 1.0 / 0.0
		h.load_fp_reg(0, ld_to_ext80(0.0L));
		h.exec_cmd(static_cast<uint16_t>((0u << 10) | (2u << 7) | 0x20u), {}, 0, 0x4100u, dr);
		// Trigger OPERR: sqrt(-1.0)
		h.load_fp_reg(0, ld_to_ext80(-1.0L));
		h.exec_cmd(static_cast<uint16_t>((0u << 10) | (2u << 7) | 0x04u), {}, 0, 0x4110u, dr);
		// Trigger SNAN: FADD SNaN, FP2
		h.exec_cmd(static_cast<uint16_t>((2u << 13) | (FMT_X << 10) | (2u << 7) | 0x22u),
		           encode_ext80({0x7FFFu, 0x8000000000000001ull}), 0, 0x4120u, dr, false);
		// Trigger OVFL + INEX2: max * 2.0
		h.load_fp_reg(0, {0x7FFEu, 0xFFFFFFFFFFFFFFFFull});
		h.load_fp_reg(2, ld_to_ext80(2.0L));
		h.exec_cmd(static_cast<uint16_t>((0u << 10) | (2u << 7) | 0x23u), {}, 0, 0x4130u, dr);

		char ctx[64];
		std::snprintf(ctx, sizeof(ctx), "TrapSuppression mask=$%04X", emask);
		h.verify_arch_state(0, ctx);
	}
}

// ============================================================================
// Suite 3: All 22 FMOVECR Constants & All 19 Transcendentals
// ============================================================================
void run_suite3_fmovecr_transcendentals(LockstepHarness &h) {
	std::printf("[Suite 3] All 22 FMOVECR constants & all 19 CORDIC transcendentals...\n");
	h.hw_reset();
	DialogResult dr;

	const uint8_t rom_offs[] = {
		0x00, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
		0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
		0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F,
		0x01, 0x10 // undocumented
	};
	for (int prec = 0; prec < 3; prec++) {
		for (int rnd = 0; rnd < 4; rnd++) {
			h.set_fpcr_fpsr_fpiar(static_cast<uint32_t>((prec << 6) | (rnd << 4)), 0, 0);
			for (size_t i = 0; i < sizeof(rom_offs); i++) {
				int fp = static_cast<int>(i % 8);
				uint16_t cmd = static_cast<uint16_t>((2u << 13) | (7u << 10) | (fp << 7) | rom_offs[i]);
				h.exec_cmd(cmd, {}, 0, 0x5000u, dr);
				if ((i % 8) == 7) h.verify_arch_state(0, "FMOVECR batch");
			}
			h.verify_arch_state(0, "FMOVECR end");
		}
	}

	const uint8_t trans_ops[] = {
		0x02, 0x06, 0x08, 0x09, 0x0A, 0x0C, 0x0D, 0x0E, 0x0F,
		0x10, 0x11, 0x12, 0x14, 0x15, 0x16, 0x19, 0x1C, 0x1D
	};
	const Ext80 args[] = {
		{0x0000, 0x0000000000000000ull}, // +0
		{0x8000, 0x0000000000000000ull}, // -0
		{0x7FFF, 0x8000000000000000ull}, // +Inf
		{0xFFFF, 0x8000000000000000ull}, // -Inf
		{0x7FFF, 0xFFFFFFFFFFFFFFFFull}, // QNaN
		{0x7FFF, 0x8000000000000001ull}, // SNaN
		ld_to_ext80(0.25L),
		ld_to_ext80(-0.6L),
		ld_to_ext80(1.0L),
		ld_to_ext80(-1.0L),
		ld_to_ext80(3.7L),
		ld_to_ext80(1000.0L),
		ld_to_ext80(1e-7L),
		ld_to_ext80(1e7L)
	};

	// Reset FP0..FP7 and control state between FMOVECR and Transcendentals
	SavedFrame null_f{FMT_NULL, {}, false, {}, 0};
	h.do_frestore(null_f, null_f);
	h.set_fpcr_fpsr_fpiar(0, 0, 0);
	for (const Ext80 &x : args) {
		for (uint8_t op : trans_ops) {
			h.load_fp_reg(0, x);
			h.load_fp_reg(1, {0x0000, 0x0000000000000000ull});
			h.exec_cmd(static_cast<uint16_t>((0u << 10) | (1u << 7) | op), {}, 0, 0x6000u, dr);
			char ctx[64];
			std::snprintf(ctx, sizeof(ctx), "Trans op=$%02X", op);
			uint8_t bug_mask = 0;
			h.verify_transcendental_state(op, x, 1u << 1, ctx, 0x6000u, 1, -1, &bug_mask);
			h.sync_fp_reg(1, (bug_mask & (1u << 1)) != 0, 0x6000u);
		}
		// FSINCOS: distinct FPc != FPs and overlapping FPc == FPs
		h.load_fp_reg(0, x);
		h.exec_cmd(static_cast<uint16_t>((0u << 10) | (1u << 7) | 0x32u), {}, 0, 0x6010u, dr); // sin->FP1, cos->FP2
		uint8_t sc1_bug_mask = 0;
		h.verify_transcendental_state(0x32u, x, (1u << 1) | (1u << 2), "FSINCOS FP2:FP1", 0x6010u, 1, 2, &sc1_bug_mask);
		h.sync_fp_reg(2, (sc1_bug_mask & (1u << 2)) != 0, 0x6010u);
		h.sync_fp_reg(1, (sc1_bug_mask & (1u << 1)) != 0, 0x6010u);

		h.load_fp_reg(0, x);
		h.exec_cmd(static_cast<uint16_t>((0u << 10) | (4u << 7) | 0x34u), {}, 0, 0x6020u, dr); // FP4:FP4
		uint8_t sc2_bug_mask = 0;
		h.verify_transcendental_state(0x34u, x, 1u << 4, "FSINCOS FP4:FP4", 0x6020u, 4, 4, &sc2_bug_mask);
		h.sync_fp_reg(4, (sc2_bug_mask & (1u << 4)) != 0, 0x6020u);
	}

	// Oracle regression cases for Cluster F (#2/#3 near-pi/2, #5 large FTANH, #12 huge-arg trig INEX2 trap)
	{
		struct OracleTransCase {
			uint8_t op;
			int src;
			int dst;
			int cos_reg;
			Ext80 val;
			uint32_t fpcr;
			uint32_t pre_fpsr;
			const char *ctx;
		};
		const OracleTransCase oracle_cases[] = {
			{0x0Eu, 5, 0, -1, {0x4000u, 0xC90FDAA22168C000ull}, 0x0000B5A0u, 0x00000080u, "Oracle #2/#3 FSIN pi_dbl"},
			{0x0Eu, 5, 0, -1, {0x4000u, 0xC90FDAA22168C000ull}, 0x000002A0u, 0x00000000u, "Oracle #2/#3 FSIN pi_dbl INEX2 trap"},
			{0x32u, 0, 1,  2, {0x3FFFu, 0xC90FDAA22168C235ull}, 0x00000200u, 0x00000000u, "Oracle #2/#3 FSINCOS pi/2 INEX2 trap"},
			{0x09u, 4, 4, -1, {0xC004u, 0xB400000000000000ull}, 0x00000080u, 0x000000C0u, "Oracle #5 FTANH(-45.0) RN"},
			{0x09u, 4, 4, -1, {0xC004u, 0xB400000000000000ull}, 0x000000B0u, 0x00000000u, "Oracle #5 FTANH(-45.0) RP"},
			{0x09u, 4, 4, -1, {0xC004u, 0xB400000000000000ull}, 0x00000280u, 0x00000000u, "Oracle #5 FTANH(-45.0) INEX2 trap"},
			{0x09u, 4, 1, -1, {0x4003u, 0xB800000000000000ull}, 0x00000020u, 0x00000000u, "Oracle #5 FTANH(+23.0) RM"},
			{0x0Eu, 0, 3, -1, {0xC116u, 0xCFC1450000000000ull}, 0x00005780u, 0x00000000u, "Oracle #12 FSIN huge INEX2 trap"},
			{0x1Du, 3, 3, -1, {0xC116u, 0xCFC1450000000000ull}, 0x00000200u, 0x00000000u, "Oracle #12 FCOS huge self-dst trap"},
			{0x08u, 0, 0, -1, {0xBBCDu, 0x8000000000000000ull}, 0x00000090u, 0x00000000u, "Oracle #26 FETOXM1(-2^-1074) DBL|RZ"},
			{0x0Du, 7, 7, -1, {0xBFE6u, 0xF4BCA9FFFFFFD800ull}, 0x00000030u, 0x00000000u, "Oracle #26 FATANH EXT|RP"},
			{0x14u, 3, 3, -1, {0x3FFEu, 0xFFFFFFFFFFFFF800ull}, 0x00000090u, 0x00000000u, "Oracle ST_LOG_PREP FLOGN(1-2^-53) DBL|RZ"},
			{0x15u, 3, 3, -1, {0x3FFEu, 0xFFFFFFFFFFFFFFFFull}, 0x00000080u, 0x00000000u, "Oracle ST_LOG_PREP FLOG10(1-2^-64) DBL|RN"},
			{0x16u, 3, 3, -1, {0x3FFEu, 0xFFFFFFFFFFFFFFFFull}, 0x00000210u, 0x00000000u, "Oracle ST_LOG_PREP FLOG2(1-2^-64) INEX2 trap"},
			{0x14u, 0, 0, -1, {0x3FFFu, 0x80000000000003D2ull}, 0x00000020u, 0x00000000u, "Oracle ST_LOG_PREP FLOGN(1+eps) EXT|RM"},
			{0x0Fu, 2, 2, -1, {0x3FFFu, 0xC90FDAA22168C234ull}, 0x00000010u, 0x00000000u, "Oracle #2/#3 FTAN(pi/2-1ulp) EXT|RZ"},
			{0x0Fu, 6, 6, -1, {0x3FFFu, 0xC90FDAA22168C000ull}, 0x00000090u, 0x00000000u, "Oracle #2/#3 FTAN(pi/2_dbl) DBL|RZ"},
			{0x1Du, 0, 0, -1, {0xC00Bu, 0xF3B8000000000000ull}, 0x00000000u, 0x00000000u, "Oracle #2/#3 FCOS(-7790) EXT|RN"},
			{0x1Du, 4, 4, -1, {0x4005u, 0xF825AFD62C34F000ull}, 0x00000030u, 0x00000000u, "Oracle #2/#3 FCOS(<2^-5) EXT|RP"},
			{0x0Eu, 0, 4, -1, {0x4005u, 0xFFFFFF0000000000ull}, 0x00008500u, 0x000300A8u, "Oracle Q4.72 false-exact Event 1 FSIN"},
			{0x06u, 4, 0, -1, {0x3FFFu, 0x9137814C468DDE0Bull}, 0x0000E500u, 0x01900088u, "Oracle Q4.72 false-exact Event 7 FLOGNP1"},
			{0x1Cu, 1, 0, -1, {0x3FFEu, 0xFFFFFFFFFFFFFFFFull}, 0x00000010u, 0x08810088u, "Oracle #26 Event 8 FACOS(1-2^-64)"},
			{0x1Cu, 1, 4, -1, {0xBFFEu, 0xFFFFFFFFFFFFFFFFull}, 0x00000010u, 0x00A002C8u, "Oracle #26 FACOS(-(1-2^-64))"},
			{0x0Cu, 1, 4, -1, {0x3FFEu, 0xFFFFFFFFFFFFFFFFull}, 0x00000210u, 0x00000000u, "Oracle #26 FASIN(1-2^-64) INEX2 trap"},
			{0x1Cu, 1, 4, -1, {0x3FFFu, 0x8000000000000000ull}, 0x00000200u, 0x00000000u, "FACOS(+1.0) exact zero"},
			{0x10u, 6, 1, -1, {0xBFFFu, 0xB1443F0000000000ull}, 0x00003F20u, 0x04EB00C8u, "Oracle Q4.72 false-exact Event 13 FETOX INEX2 trap"},
			{0x1Du, 7, 5, -1, {0x4002u, 0xB000000000000000ull}, 0x0000F200u, 0x0C2020C8u, "Oracle #2/#3 + libm ULP Event 14 FCOS(11.0)"},
		};
		for (const auto &tc : oracle_cases) {
			h.set_fpcr_fpsr_fpiar(tc.fpcr, tc.pre_fpsr, 0, 0x6100u);
			h.load_fp_reg(tc.src, tc.val, 0x6100u);
			uint16_t cmd = static_cast<uint16_t>((tc.src << 10) | (tc.dst << 7) | tc.op);
			h.exec_cmd(cmd, {}, 0, 0x6100u, dr, true, &tc.val);
			uint8_t ulp_mask = static_cast<uint8_t>((1u << tc.dst) | ((tc.cos_reg >= 0) ? (1u << tc.cos_reg) : 0u));
			uint8_t bug_mask = 0;
			h.verify_transcendental_state(tc.op, tc.val, ulp_mask, tc.ctx, 0x6100u,
			                              tc.dst, tc.cos_reg, &bug_mask);
			if (tc.cos_reg >= 0) h.sync_fp_reg(tc.cos_reg, ((bug_mask >> tc.cos_reg) & 1u) != 0, 0x6100u);
			h.sync_fp_reg(tc.dst, ((bug_mask >> tc.dst) & 1u) != 0, 0x6100u);
		}
		h.set_fpcr_fpsr_fpiar(0, 0, 0, 0x6100u);
	}
}

// ============================================================================
// Suite 4: FMOVEM, Conditionals (BSUN), & Concurrent CU Overlap
// ============================================================================
void run_suite4_fmovem_cond_cu(LockstepHarness &h) {
	std::printf("[Suite 4] FMOVEM.X/.L, 32 Conditionals (+BSUN), & CU Concurrent Overlap...\n");
	h.hw_reset();
	DialogResult dr;

	// FMOVEM.X static & dynamic, forward & reverse, empty & full masks
	Ext80 init[8];
	for (int i = 0; i < 8; i++) init[i] = ld_to_ext80(static_cast<long double>(i + 1) * 1.25L);
	h.load_fp_regs(0xFFu, init);
	h.verify_arch_state(0, "FMOVEM.X static full");

	// Dynamic mask load (mode 3, Dn=2 -> cmd[12:11]=3, cmd[6:4]=2) & reverse predec store (mode 0, cmd[12:11]=0)
	std::vector<uint32_t> three_regs;
	for (int i : {1, 3, 6}) {
		auto w = encode_ext80(ld_to_ext80(static_cast<long double>(i) * -3.5L));
		three_regs.insert(three_regs.end(), w.begin(), w.end());
	}
	h.exec_cmd(static_cast<uint16_t>((6u << 13) | (3u << 11) | (2u << 4)), three_regs, 0x52u, 0x7000u, dr);
	h.exec_cmd(static_cast<uint16_t>((7u << 13) | (0u << 11) | 0xA5u), {}, 0, 0x7010u, dr);
	if (dr.dut_out != dr.ref_out) h.fail("FMOVEM.X reverse store mismatch");
	// Empty mask
	h.exec_cmd(static_cast<uint16_t>((7u << 13) | (2u << 11) | 0x00u), {}, 0, 0x7020u, dr);
	h.verify_arch_state(0, "FMOVEM.X empty mask");

	// FMOVEM.L all 7 CR subsets
	for (int m = 1; m <= 7; m++) {
		std::vector<uint32_t> crs;
		if (m & 4) crs.push_back(0x0000A5FFu); // low 4 bits must mask to 0
		if (m & 2) crs.push_back(0x0FFFFFFFu); // low 3 bits must mask to 0
		if (m & 1) crs.push_back(0xCAFE1234u);
		h.exec_cmd(static_cast<uint16_t>((4u << 13) | (m << 10)), crs, 0, 0x7100u, dr);
		h.exec_cmd(static_cast<uint16_t>((5u << 13) | (m << 10)), {}, 0, 0x7110u, dr);
		if (dr.dut_out != dr.ref_out) h.fail("FMOVEM.L CR round-trip mismatch");
	}
	h.verify_arch_state(0, "FMOVEM.L subsets");

	// All 32 conditional predicates (+ invalid $20..$3F) across CC={N,Z,I,NAN} & BSUN
	const uint32_t ccs[] = {0x00000000u, 0x08000000u, 0x04000000u, 0x02000000u, 0x01000000u, 0x09000000u};
	for (int bsun_en = 0; bsun_en <= 1; bsun_en++) {
		for (uint32_t cc : ccs) {
			h.set_fpcr_fpsr_fpiar(bsun_en ? 0x00008000u : 0u, cc, 0x00001000u);
			for (uint16_t cond = 0; cond < 64; cond++) {
				h.exec_cond(cond, 0x8000u + cond * 4u, dr);
			}
			h.verify_arch_state(0, "Conditionals + BSUN");
		}
	}

	// CU Concurrency: slow FSIN + CA=0 <ea>->FPn burst on non-conflicting & conflicting regs
	h.set_fpcr_fpsr_fpiar(0, 0, 0);
	h.load_fp_reg(0, ld_to_ext80(0.7L));
	h.load_fp_reg(1, ld_to_ext80(0.5L));
	h.load_fp_reg(2, ld_to_ext80(10.0L));
	// 1) True CA=0 CU concurrency: FSIN.D <ea>->FP1 followed immediately by FADD.D <ea>->FP2 & FADD.S <ea>->FP1
	h.exec_cmd(static_cast<uint16_t>((2u << 13) | (FMT_D << 10) | (1u << 7) | 0x0Eu),
	           encode_f64(f64_bits(0.7)), 0, 0x9000u, dr, true);
	h.exec_cmd(static_cast<uint16_t>((2u << 13) | (FMT_D << 10) | (2u << 7) | 0x22u),
	           encode_f64(f64_bits(2.5)), 0, 0x9004u, dr, true);
	h.exec_cmd(static_cast<uint16_t>((2u << 13) | (FMT_S << 10) | (1u << 7) | 0x22u),
	           {f32_bits(1.0f)}, 0, 0x9008u, dr, true);
	h.verify_arch_state(1u << 1, "CU CA=0 concurrent burst");
	h.sync_fp_reg_to_ref(1, 0x900Cu);

	// 2) Wait-state interlock: back-to-back CIR_COMMAND during active reg-to-reg FSIN
	h.ops_run++;
	h.cir_wr16(CIR_COMMAND, static_cast<uint16_t>((0u << 10) | (1u << 7) | 0x0Eu), true, true);
	h.exec_cmd(static_cast<uint16_t>((2u << 13) | (FMT_D << 10) | (2u << 7) | 0x22u),
	           encode_f64(f64_bits(2.5)), 0, 0x9010u, dr, true);
	h.verify_arch_state(1u << 1, "CU back-to-back wait-state overlap");

	// Deferred CU exception test: enabled DZ on CA=0 FDIV.S 0.0, FP3 -> next op gets $1C32
	h.set_fpcr_fpsr_fpiar(0x00000400u, 0, 0); // Enable DZ
	h.load_fp_reg(3, ld_to_ext80(5.0L));
	h.exec_cmd(static_cast<uint16_t>((2u << 13) | (FMT_S << 10) | (3u << 7) | 0x20u),
	           {0x00000000u}, 0, 0x9100u, dr, true);
	h.sync_deferred(0x9110u, dr);
	if (!dr.took_exc || !dr.exc_pre || dr.exc_vec != 50) {
		h.fail("CU concurrent FDIV by 0 did not raise deferred $1C32 Vec 50");
	}
	h.verify_arch_state(0, "CU deferred DZ");
}

// ============================================================================
// Suite 5: Randomized 1,000,000+ Differential Lockstep Fuzzer
// ============================================================================
void run_suite5_random(LockstepHarness &h, uint64_t target_ops, uint64_t seed) {
	std::printf("[Suite 5] Randomized differential lockstep (%llu ops, seed=0x%016llX)...\n",
	            static_cast<unsigned long long>(target_ops),
	            static_cast<unsigned long long>(seed));
	h.hw_reset();
	XorShift64 rng(seed);
	DialogResult dr;

	const uint8_t fast_ops[] = {
		0x00, 0x01, 0x03, 0x18, 0x1A, 0x1E, 0x1F,
		0x22, 0x23, 0x26, 0x27, 0x28, 0x38, 0x3A
	};
	const uint8_t med_ops[] = {0x04, 0x20, 0x21, 0x24, 0x25};
	const uint8_t trans_ops[] = {
		0x02, 0x06, 0x08, 0x09, 0x0A, 0x0C, 0x0D, 0x0E, 0x0F,
		0x10, 0x11, 0x12, 0x14, 0x15, 0x16, 0x19, 0x1C, 0x1D
	};
	const uint8_t rom_offs[] = {
		0x00, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
		0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
		0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F
	};

	// Seed FP0..FP7 with valid values
	Ext80 init[8];
	for (int i = 0; i < 8; i++) init[i] = random_ext80(rng);
	h.load_fp_regs(0xFFu, init);

	uint64_t start_ops = h.ops_run;
	uint64_t next_report = start_ops + (target_ops >= 100000 ? 100000 : target_ops / 4 + 1);
	int batch_count = 0;
	uint32_t cur_fpcr = 0;

	while ((h.ops_run - start_ops) < target_ops) {
		uint32_t pc = 0x10000u + (rng.u32() & 0xFFFFCu);
		int roll = rng.range(0, 99);

		if (roll < 55) {
			// Fast reg-to-reg or <ea>->FPn IEEE-754 op
			uint8_t op = fast_ops[rng.range(0, sizeof(fast_ops) - 1)];
			int dst = rng.range(0, 7);
			if (rng.range(0, 1) == 0) {
				int src = rng.range(0, 7);
				uint16_t cmd = static_cast<uint16_t>((src << 10) | (dst << 7) | op);
				h.exec_cmd(cmd, {}, 0, pc, dr);
			} else {
				int fmt = rng.range(0, 6);
				if (fmt == FMT_P) fmt = (rng.range(0, 2) == 0) ? FMT_P : FMT_D;
				auto in = random_mem_operand(rng, fmt);
				uint16_t cmd = static_cast<uint16_t>((2u << 13) | (fmt << 10) | (dst << 7) | op);
				bool concurrent = (rng.range(0, 2) == 0);
				h.exec_cmd(cmd, in, 0, pc, dr, concurrent);
				if (concurrent && (cur_fpcr & 0x0200u) != 0) {
					h.sync_deferred(pc, dr);
				}
			}
			batch_count++;
		} else if (roll < 72) {
			// FMOVE.<fmt> FPn -> <ea>
			int src = rng.range(0, 7);
			int fmt = rng.range(0, 7);
			int k = rng.range(-64, 63);
			uint16_t cmd = (fmt == FMT_P)
				? static_cast<uint16_t>((3u << 13) | (FMT_P << 10) | (src << 7) | (k & 0x7F))
				: (fmt == FMT_PDYN)
					? static_cast<uint16_t>((3u << 13) | (FMT_PDYN << 10) | (src << 7) | (rng.range(0, 7) << 4))
					: static_cast<uint16_t>((3u << 13) | (fmt << 10) | (src << 7));
			h.exec_cmd(cmd, {}, static_cast<uint32_t>(k), pc, dr);
			if (fmt == FMT_P || fmt == FMT_PDYN) {
				if (!dr.took_exc) {
					verify_fmove_p_store(h, src, k, pc, dr, "Random FMOVE.P store");
				}
				h.sync_oracle_fmove_p_inex(src, k, pc, nullptr, nullptr, &dr.dut_out);
			} else if (!dr.took_exc && dr.dut_out != dr.ref_out) {
				char buf[96];
				std::snprintf(buf, sizeof(buf), "Random FMOVE store fmt=%d mismatch", fmt);
				h.fail(buf);
			}
			batch_count++;
		} else if (roll < 80) {
			// FMOVECR / FPCR / Conditionals / FMOVEM
			int sub = rng.range(0, 3);
			if (sub == 0) {
				int dst = rng.range(0, 7);
				uint8_t off = rom_offs[rng.range(0, sizeof(rom_offs) - 1)];
				h.exec_cmd(static_cast<uint16_t>((2u << 13) | (7u << 10) | (dst << 7) | off), {}, 0, pc, dr);
			} else if (sub == 1) {
				uint32_t prec = static_cast<uint32_t>(rng.range(0, 2)) << 6;
				uint32_t rnd = static_cast<uint32_t>(rng.range(0, 3)) << 4;
				uint32_t emask = (rng.range(0, 3) == 0) ? (rng.u32() & 0xFF00u) : 0u;
				cur_fpcr = prec | rnd | emask;
				h.set_fpcr_fpsr_fpiar(cur_fpcr, rng.u32() & 0x0FF0FF00u, pc);
			} else if (sub == 2) {
				uint16_t cond = static_cast<uint16_t>(rng.range(0, 35));
				h.exec_cond(cond, pc, dr);
			} else {
				uint8_t mask = static_cast<uint8_t>(rng.u32() & 0xFFu);
				h.exec_cmd(static_cast<uint16_t>((7u << 13) | (2u << 11) | mask), {}, 0, pc, dr);
				if (dr.dut_out != dr.ref_out) h.fail("Random FMOVEM.X store mismatch");
			}
			batch_count++;
		} else if (roll < 92) {
			// FSQRT / FDIV / FMOD / FREM / FSGLDIV
			uint8_t op = med_ops[rng.range(0, sizeof(med_ops) - 1)];
			int src = rng.range(0, 7);
			int dst = rng.range(0, 7);
			h.exec_cmd(static_cast<uint16_t>((src << 10) | (dst << 7) | op), {}, 0, pc, dr);
			batch_count++;
		} else if (roll < 99) {
			// CORDIC transcendentals (+ FSINCOS)
			if (batch_count > 0) {
				h.verify_arch_state(0, "Pre-transcendental batch", pc);
				batch_count = 0;
			}
			int src = rng.range(0, 7);
			int dst = rng.range(0, 7);
			ArchState pre_src_d, pre_src_r;
			if (!h.read_fp_regs_raw_side(true, false, pre_src_d, pre_src_r, pc)) break;
			Ext80 src_x = pre_src_d.fp[src];

			uint8_t bug_mask = 0;
			if (rng.range(0, 7) == 0) {
				int cos_fp = rng.range(0, 7);
				uint8_t op = static_cast<uint8_t>(0x30u | cos_fp);
				h.exec_cmd(static_cast<uint16_t>((src << 10) | (dst << 7) | op), {}, 0, pc, dr, true, &src_x);
				uint8_t ulp_mask = static_cast<uint8_t>((1u << dst) | (1u << cos_fp));
				h.verify_transcendental_state(op, src_x, ulp_mask, "Random FSINCOS", pc,
				                              dst, cos_fp, &bug_mask);
				if (!h.sync_fp_reg(cos_fp, ((bug_mask >> cos_fp) & 1u) != 0, pc)) break;
			} else {
				uint8_t op = trans_ops[rng.range(0, sizeof(trans_ops) - 1)];
				h.exec_cmd(static_cast<uint16_t>((src << 10) | (dst << 7) | op), {}, 0, pc, dr, true, &src_x);
				uint8_t ulp_mask = static_cast<uint8_t>(1u << dst);
				h.verify_transcendental_state(op, src_x, ulp_mask, "Random Transcendental", pc,
				                              dst, -1, &bug_mask);
			}
			// Keep FP0..FP7 bit-identical after <=1 ULP transcendental check
			if (!h.sync_fp_reg(dst, ((bug_mask >> dst) & 1u) != 0, pc)) break;
		} else {
			// Mid-instruction FSAVE + clobber + FRESTORE preemption
			if (batch_count > 0) {
				h.verify_arch_state(0, "Pre-preempt batch", pc);
				batch_count = 0;
			}
			int src = rng.range(0, 7);
			int dst = rng.range(0, 7);
			uint8_t op = trans_ops[rng.range(0, sizeof(trans_ops) - 1)];
			ArchState pre_src_d, pre_src_r;
			if (!h.read_fp_regs_raw_side(true, false, pre_src_d, pre_src_r, pc)) break;
			Ext80 src_x = pre_src_d.fp[src];

			h.ops_run++;
			h.cir_wr16(CIR_COMMAND, static_cast<uint16_t>((src << 10) | (dst << 7) | op), true, true);
			int delay = rng.range(0, 90);
			if (delay > 0) {
				uint16_t dr16 = 0, rr16 = 0;
				if (h.cir_rd16(CIR_RESPONSE, dr16, rr16, true, true)) {
					bool wr_d = (dr16 & 0x4000u) != 0;
					bool wr_r = (rr16 & 0x4000u) != 0;
					if (wr_d || wr_r) h.cir_wr32(CIR_INSTADDR, pc, wr_d, wr_r);
				}
			}
			for (int c = 0; c < delay; c++) h.step_clk40();

			SavedFrame sd, sr;
			h.do_fsave(sd, sr);
			ArchState pre_d, pre_r;
			h.read_cr_raw_side(true, true, pre_d.fpcr, pre_d.fpsr, pre_d.fpiar,
			                   pre_r.fpcr, pre_r.fpsr, pre_r.fpiar, pc);
			h.read_fp_regs_raw_side(true, true, pre_d, pre_r, pc);

			SavedFrame null_f{FMT_NULL, {}, false, {}, 0};
			h.do_frestore(null_f, null_f);
			h.exec_cmd(0x5C00u, {}, 0, pc, dr);
			h.set_fpcr_fpsr_fpiar(0x00000030u, 0x04000000u, 0xAAAAAAAAu, pc);
			h.do_frestore(null_f, null_f);
			h.set_cr_side(true, false, pre_d.fpcr, pre_d.fpsr, pre_d.fpiar, pc);
			h.set_cr_side(false, true, pre_r.fpcr, pre_r.fpsr, pre_r.fpiar, pc);
			h.load_fp_regs_side(true, false, 0xFFu, pre_d.fp, pc);
			h.load_fp_regs_side(false, true, 0xFFu, pre_r.fp, pc);
			h.do_frestore(sd, sr);

			DialogResult dd, rd;
			h.finish_both_sides(pc, dd, rd);
			uint8_t bug_mask = 0;
			h.verify_transcendental_state(op, src_x, static_cast<uint8_t>(1u << dst),
			                              "Random FSAVE/FRESTORE", pc, dst, -1, &bug_mask);
			if (!h.sync_fp_reg(dst, ((bug_mask >> dst) & 1u) != 0, pc)) break;
		}

		if (batch_count >= 8) {
			h.verify_arch_state(0, "Random batch", pc);
			batch_count = 0;
		}

		if (h.mismatches >= 20) {
			std::printf("Aborting after %llu mismatches.\n", static_cast<unsigned long long>(h.mismatches));
			break;
		}

		if (h.verbose && h.ops_run >= next_report) {
			std::printf("  ... %llu / %llu ops (cycles=%llu, mismatches=%llu)\n",
			            static_cast<unsigned long long>(h.ops_run - start_ops),
			            static_cast<unsigned long long>(target_ops),
			            static_cast<unsigned long long>(h.clk40_cycles),
			            static_cast<unsigned long long>(h.mismatches));
			next_report += 100000;
		}
	}

	if (batch_count > 0 && h.mismatches < 20) {
		h.verify_arch_state(0, "Final random batch");
	}
}

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);

	uint64_t count = 1000000;
	uint64_t seed = 0x68882C4ULL;
	bool smoke = false;
	bool verbose = false;

	for (int i = 1; i < argc; i++) {
		if (std::strcmp(argv[i], "--count") == 0 && i + 1 < argc) {
			count = std::strtoull(argv[++i], nullptr, 0);
		} else if (std::strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
			seed = std::strtoull(argv[++i], nullptr, 0);
		} else if (std::strcmp(argv[i], "--smoke") == 0) {
			smoke = true;
			count = 5000;
		} else if (std::strcmp(argv[i], "--verbose") == 0) {
			verbose = true;
		}
	}

	LockstepHarness h;
	h.verbose = verbose || !smoke;

	run_suite1_fsave_frestore(h);
	if (h.mismatches == 0) run_suite2_corners_and_formats(h);
	if (h.mismatches == 0) run_suite3_fmovecr_transcendentals(h);
	if (h.mismatches == 0) run_suite4_fmovem_cond_cu(h);
	if (h.mismatches == 0) run_suite5_random(h, count, seed);

	std::printf("\nfpu_lockstep summary: ops=%llu, cycles=%llu, mismatches=%llu\n",
	            static_cast<unsigned long long>(h.ops_run),
	            static_cast<unsigned long long>(h.clk40_cycles),
	            static_cast<unsigned long long>(h.mismatches));
	return (h.mismatches == 0) ? 0 : 1;
}
