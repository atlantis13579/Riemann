#pragma once

#include <cstring>
#include "Vector2.h"

namespace Maths
{
	class Matrix2
	{
	public:
		float mat[2][2];

		Matrix2()
		{
		}

		explicit Matrix2(float mm[2][2])
		{
			std::memcpy(mat, mm, sizeof(mat));
		}

		explicit Matrix2(float a00, float a01,
			float a10, float a11)
		{
			mat[0][0] = a00; mat[0][1] = a01;
			mat[1][0] = a10; mat[1][1] = a11;
		}

		explicit Matrix2(float a00, float a11)
		{
			mat[0][0] = a00; mat[0][1] = 0.0f;
			mat[1][0] = 0.0f; mat[1][1] = a11;
		}

		explicit Matrix2(const Vector2& c0, const Vector2& c1)
		{
			mat[0][0] = c0.x; mat[0][1] = c1.x;
			mat[1][0] = c0.y; mat[1][1] = c1.y;
		}

		inline Matrix2(const Matrix2& mm)
		{
			std::memcpy(mat, mm.mat, sizeof(mat));
		}

		inline void		LoadZero()
		{
			std::memset(mat, 0, sizeof(mat));
		}

		inline void		LoadIdentiry()
		{
			mat[0][0] = 1; mat[0][1] = 0;
			mat[1][0] = 0; mat[1][1] = 1;
		}

		void		LoadRotation(float angle)
		{
			const float c = cosf(angle);
			const float s = sinf(angle);
			mat[0][0] = c;
			mat[0][1] = -s;
			mat[1][0] = s;
			mat[1][1] = mat[0][0];
		}

		inline Matrix2	operator+(const Matrix2& mm) const
		{
			return Matrix2(
				mat[0][0] + mm.mat[0][0], mat[0][1] + mm.mat[0][1],
				mat[1][0] + mm.mat[1][0], mat[1][1] + mm.mat[1][1]);
		}

		inline Matrix2	operator-(const Matrix2& mm) const
		{
			return Matrix2(
				mat[0][0] - mm.mat[0][0], mat[0][1] - mm.mat[0][1],
				mat[1][0] - mm.mat[1][0], mat[1][1] - mm.mat[1][1]);
		}

		inline Matrix2& operator=(const Matrix2& rhs)
		{
			std::memcpy(mat, rhs.mat, sizeof(mat));
			return *this;
		}

		inline Matrix2	operator*(const Matrix2& mm) const
		{
			return Matrix2(
				mat[0][0] * mm.mat[0][0] + mat[0][1] * mm.mat[1][0],
				mat[0][0] * mm.mat[0][1] + mat[0][1] * mm.mat[1][1],
				mat[1][0] * mm.mat[0][0] + mat[1][1] * mm.mat[1][0],
				mat[1][0] * mm.mat[0][1] + mat[1][1] * mm.mat[1][1]);
		}

		inline Matrix2	operator*(float k) const
		{
			return Matrix2(
				mat[0][0] * k, mat[0][1] * k,
				mat[1][0] * k, mat[1][1] * k);
		}

		inline Vector2	operator*(const Vector2& vec) const
		{
			return Vector2(
				mat[0][0] * vec.x + mat[0][1] * vec.y,
				mat[1][0] * vec.x + mat[1][1] * vec.y);
		}

		inline Matrix2& operator+=(const Matrix2& mm)
		{
			for (int i = 0; i < 2; i++)
				for (int j = 0; j < 2; j++)
					mat[i][j] += mm[i][j];
			return *this;
		}

		inline Matrix2& operator-=(const Matrix2& mm)
		{
			for (int i = 0; i < 2; i++)
				for (int j = 0; j < 2; j++)
					mat[i][j] -= mm[i][j];
			return *this;
		}

		inline Matrix2& operator*=(const Matrix2& mm)
		{
			float m[3][3];
			for (int i = 0; i < 2; i++)
				for (int j = 0; j < 2; j++)
					m[i][j] = mat[i][0] * mm.mat[0][j] + mat[i][1] * mm.mat[1][j];
			std::memcpy(mat, m, sizeof(mat));
            return *this;
		}

		inline Matrix2& operator*=(float k)
		{
			for (int i = 0; i < 2; i++)
				for (int j = 0; j < 2; j++)
					mat[i][j] *= k;
			return *this;
		}

		inline Matrix2& operator/=(float k)
		{
			for (int i = 0; i < 2; i++)
				for (int j = 0; j < 2; j++)
					mat[i][j] /= k;
			return *this;
		}

		inline const float* Data() const
		{
			return mat[0];
		}

		inline float* Data()
		{
			return mat[0];
		}

		inline float operator()(int i, int j) const
		{
			return mat[i][j];
		}

		inline float& operator()(int i, int j)
		{
			return mat[i][j];
		}

		inline const Vector2& operator[](int i) const
		{
			const Vector2* row = static_cast<const Vector2*>((const void*)mat);
			return row[i];
		}

		inline Vector2& operator[](int i)
		{
			Vector2* row = static_cast<Vector2*>((void*)mat);
			return row[i];
		}

		inline const Vector2& Row(int i) const
		{
			const Vector2* row = static_cast<const Vector2*>((const void*)mat);
			return row[i];
		}

		inline Vector2& Row(int i)
		{
			Vector2* row = static_cast<Vector2*>((void*)mat);
			return row[i];
		}

		class ColumnProxy
		{
		public:
			operator Vector2() const
			{
				const Matrix2& mat = *m_mat;
				return Vector2(mat[0][m_index], mat[1][m_index]);
			}

			const Vector2& operator=(const Vector2& c)
			{
				Matrix2& mat = *m_mat;
				mat[0][m_index] = c.x;
				mat[1][m_index] = c.y;
				return c;
			}

		private:
			friend class Matrix2;

			ColumnProxy(Matrix2* _owner, int idx) : m_mat(_owner), m_index(idx) {}

			Matrix2* m_mat{ nullptr };
			int		 m_index;
		};

		inline ColumnProxy Column(int i)
		{
			return ColumnProxy(this, i);
		}

		inline Vector2 Column(int i) const
		{
			return Vector2(mat[0][i], mat[1][i]);
		}

		inline void SetColumn(int i, const Vector2& c)
		{
			mat[0][i] = c.x;
			mat[1][i] = c.y;
		}

		inline float	Trace() const
		{
			return mat[0][0] + mat[1][1];
		}

		inline float	Determinant() const
		{
			return mat[0][0] * mat[1][1] - mat[0][1] * mat[1][0];
		}

		float		L1Norm() const
		{
			float l1_norm = 0.0f;
			const float* p = (const float*)this;
			for (int i = 0; i < 4; ++i)
			{
				l1_norm += fabsf(p[i]);
			}
			return l1_norm;
		}

		float		L2Norm() const
		{
			float l2_norm = 0.0f;
			const float* p = (const float*)this;
			for (int i = 0; i < 4; ++i)
			{
				l2_norm += p[i] * p[i];
			}
			return sqrtf(l2_norm);
		}

		bool		Invertible() const
		{
			float d = Determinant();
			return fabsf(d) > 1e-6;
		}

		Matrix2		Inverse() const
		{
			float d = Determinant();
			// Warning!!! Assume d != 0
			d = 1.0f / d;
			return Matrix2(
				mat[1][1] * d, -mat[0][1] * d,
				-mat[1][0] * d, mat[0][0] * d);
		}

		Matrix2		Transpose() const
		{
			return Matrix2(mat[0][0], mat[1][0],
				mat[0][1], mat[1][1]);
		}

		// Solve AX = B
		bool		Solve(const Vector2& b, Vector2& x)
		{
			float det = Determinant();
			if (fabsf(det) < 1e-6)
			{
				return false;
			}
			x.x = (mat[1][1] * b.x - mat[0][1] * b.y) / det;
			x.y = (mat[0][0] * b.y - mat[1][0] * b.x) / det;
			return true;
		}

		// static
		static Matrix2	ComputeCovarianceMatrix(const Vector2* v, int n)
		{
			if (v == nullptr || n <= 0)
			{
				return Matrix2::Zero();
			}
			Vector2 mean = Vector2::Zero();
			for (int i = 0; i < n; ++i)
			{
				mean += v[i];
			}
			mean *= (1.0f / n);

			float c00 = 0, c01 = 0, c11 = 0;
			for (int i = 0; i < n; ++i)
			{
				c00 += (v[i].x - mean.x) * (v[i].x - mean.x);
				c01 += (v[i].x - mean.x) * (v[i].y - mean.y);
				c11 += (v[i].y - mean.y) * (v[i].y - mean.y);
			}

			Matrix2 covariance_matrix = Matrix2(c00, c01, c01, c11);
			covariance_matrix *= (1.0f / n);
			return covariance_matrix;
		}

		void		SolveEigenSymmetric(float EigenValue[2], Vector2 EigenVector[2]) const
		{
			const float a = mat[0][0];
			const float b = mat[0][1];
			const float d = mat[1][1];
			const float tr = fabsf(a) + fabsf(d);

			// The matrix is diagonal within numerical round-off
			if (fabsf(b) <= 1e-12f || (fabsf(b) + tr == tr))
			{
				if (a <= d)
				{
					EigenValue[0] = a;
					EigenValue[1] = d;
					EigenVector[0] = Vector2(1.0f, 0.0f);
					EigenVector[1] = Vector2(0.0f, 1.0f);
				}
				else
				{
					EigenValue[0] = d;
					EigenValue[1] = a;
					EigenVector[0] = Vector2(0.0f, 1.0f);
					EigenVector[1] = Vector2(1.0f, 0.0f);
				}
				return;
			}

			const float trace = a + d;
			const float diff = a - d;
			const float delta = sqrtf(diff * diff + 4.0f * b * b);
			EigenValue[0] = (trace - delta) * 0.5f;
			EigenValue[1] = (trace + delta) * 0.5f;

			float vx = 0.0f;
			float vy = 0.0f;
			if (diff >= 0.0f)
			{
				vx = b;
				vy = -0.5f * (diff + delta);
			}
			else
			{
				vx = 0.5f * (-diff + delta);
				vy = -b;
			}
			const float len = sqrtf(vx * vx + vy * vy);
			if (len > 1e-20f)
			{
				const float inv = 1.0f / len;
				vx *= inv;
				vy *= inv;
			}
			else
			{
				vx = 1.0f;
				vy = 0.0f;
			}

			EigenVector[0] = Vector2(vx, vy);
			EigenVector[1] = Vector2(-vy, vx);
		}

		static Matrix2 Zero()
		{
			return  Matrix2(0, 0, 0, 0);
		}

		static Matrix2 Identity()
		{
			return  Matrix2(1, 0, 0, 1);
		}
	};

	static_assert(sizeof(Matrix2) == 16, "sizeof Matrix2 is not valid");
}

using Matrix2 = Maths::Matrix2;
