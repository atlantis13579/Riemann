#pragma once

#include <cstring>
#include <stdint.h>

// https://en.wikipedia.org/wiki/Half-precision_floating-point_format

namespace Maths
{
	union Float32
	{
		float Val;
		struct
		{
			uint32_t Frac : 23;
			uint32_t Exp : 8;
			uint32_t Sign : 1;
		} IEEE;
	};

	union Float16
	{
		uint16_t Bits;
		struct
		{
			uint16_t Frac : 10;
			uint16_t Exp : 5;
			uint16_t Sign : 1;
		} IEEE;

		static Float16 FromFloat32(float src)
		{
			uint32_t fbits = 0;
			std::memcpy(&fbits, &src, sizeof(fbits));
			const uint32_t sign = (fbits >> 31) & 0x1u;
			const uint32_t exp = (fbits >> 23) & 0xffu;
			const uint32_t frac = fbits & 0x7fffffu;

			Float16 dst;
			uint16_t out_sign = static_cast<uint16_t>(sign << 15);

			if (exp == 0)
			{
				dst.Bits = out_sign;
			}
			else if (exp == 0xffu)
			{
				// Emit quiet NaN (0x7e00) for NaN inputs, or infinity (0x7c00) for INF
				if (frac != 0)
				{
					uint16_t payload = static_cast<uint16_t>(frac >> 13);
					dst.Bits = static_cast<uint16_t>(out_sign | 0x7e00u | payload);
				}
				else
				{
					dst.Bits = static_cast<uint16_t>(out_sign | 0x7c00u);
				}
			}
			else
			{
				int new_exp = static_cast<int>(exp) - 127;

				if (new_exp < -24)
				{
					dst.Bits = out_sign;
				}
				else if (new_exp < -14)
				{
					unsigned int shift = static_cast<unsigned int>(-1 - new_exp);
					uint32_t mantissa = 0x800000u | frac;
					uint16_t denorm_frac = static_cast<uint16_t>(mantissa >> shift);
					dst.Bits = static_cast<uint16_t>(out_sign | (denorm_frac & 0x3ffu));
				}
				else if (new_exp > 15)
				{
					dst.Bits = static_cast<uint16_t>(out_sign | 0x7c00u);
				}
				else
				{
					uint16_t half_exp = static_cast<uint16_t>((new_exp + 15) << 10);
					uint16_t half_frac = static_cast<uint16_t>(frac >> 13);
					dst.Bits = static_cast<uint16_t>(out_sign | half_exp | half_frac);
				}
			}

			return dst;
		}

		void FromFloat(float src)
		{
			*this = Float16::FromFloat32(src);
		}

		float ToFloat() const
		{
			const uint32_t sign = (static_cast<uint32_t>(Bits) >> 15) & 0x1u;
			const uint32_t exp = (static_cast<uint32_t>(Bits) >> 10) & 0x1fu;
			const uint32_t frac = static_cast<uint32_t>(Bits) & 0x3ffu;

			uint32_t out_bits = sign << 31;
			if (exp == 0)
			{
				if (frac != 0)
				{
					const float half_denorm = (1.0f / 16384.0f);
					const float mantissa = static_cast<float>(frac) / 1024.0f;
					const float sgn = (sign != 0) ? -1.0f : 1.0f;
					return sgn * mantissa * half_denorm;
				}
			}
			else if (exp == 31u)
			{
				if (frac != 0)
				{
					out_bits |= 0x7fc00000u | (frac << 13);
				}
				else
				{
					out_bits |= 0x7f800000u;
				}
			}
			else
			{
				out_bits |= ((exp + 112u) << 23) | (frac << 13);
			}

			float result = 0.0f;
			std::memcpy(&result, &out_bits, sizeof(result));
			return result;
		}
	};
}

using Float16 = Maths::Float16;