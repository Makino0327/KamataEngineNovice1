#define NOMINMAX
#include <Novice.h>
#include <cstdint>
#include <imgui.h>
#define _USE_MATH_DEFINES
#include <cmath>
#include <algorithm>

const char kWindowTitle[] = "LC1C_24_マキノハルト_タイトル";
struct Matrix4x4
{
	float m[4][4];
};
struct Vector2
{
	float x, y;
};
struct Vector3 {
	float x, y, z;

	Vector3 operator+(const Vector3& other) const {
		return { x + other.x, y + other.y, z + other.z };
	}

	Vector3 operator-(const Vector3& other) const {
		return { x - other.x, y - other.y, z - other.z };
	}

	Vector3 operator*(float scalar) const {
		return { x * scalar, y * scalar, z * scalar };
	}

	Vector3 operator/(float scalar) const {
		return { x / scalar, y / scalar, z / scalar };
	}

	Vector3& operator+=(const Vector3& other) {
		x += other.x;
		y += other.y;
		z += other.z;
		return *this;
	}

};
struct Vector4
{
	float x, y, z, w;
};
struct Line
{
	Vector3 origin;
	Vector3 diff;
};
struct Sphere
{
	Vector3 center;
	float radius;
};
struct Spring {
	Vector3 anchor;
	float naturalLength;
	float stiffness;
	float dampingCoefficient;
};

struct Ball
{
	Vector3 position;
	Vector3 velocity;
	Vector3 acceleration;
	float mass;
	float radius;
	unsigned int color;
};

static const int kWindowWidth = 1280;
static const int kWindowHeight = 720;

Vector3 Add(const Vector3& v1, const Vector3& v2) {
	return {
		v1.x + v2.x,
		v1.y + v2.y,
		v1.z + v2.z
	};
}
float Determinant3x3(float matrix[3][3]) {
	return matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]) -
		matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]) +
		matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
}
float Minor(const Matrix4x4& m, int row, int col) {
	float sub[3][3];
	int sub_i = 0;
	for (int i = 0; i < 4; i++) {
		if (i == row) continue;
		int sub_j = 0;
		for (int j = 0; j < 4; j++) {
			if (j == col) continue;
			sub[sub_i][sub_j] = m.m[i][j];
			sub_j++;
		}
		sub_i++;
	}

	// 3x3行列の行列式を計算
	return Determinant3x3(sub);
}
Matrix4x4 Multiply(const Matrix4x4& m1, const Matrix4x4& m2) {
	Matrix4x4 result = {};
	for (int i = 0; i < 4; ++i) {
		for (int j = 0; j < 4; ++j) {
			for (int k = 0; k < 4; ++k) {
				result.m[i][j] += m1.m[i][k] * m2.m[k][j];
			}
		}
	}
	return result;
}
Vector3 TransformWithW(const Vector3& v, const Matrix4x4& m) {
	float x = v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0] + m.m[3][0];
	float y = v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1] + m.m[3][1];
	float z = v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2] + m.m[3][2];
	float w = v.x * m.m[0][3] + v.y * m.m[1][3] + v.z * m.m[2][3] + m.m[3][3];

	if (w != 0.0f) {
		x /= w;
		y /= w;
		z /= w;
	}
	return { x, y, z };
}
Vector3 Transform(const Vector3& vector, const Matrix4x4& matrix) {
	float x = vector.x * matrix.m[0][0] + vector.y * matrix.m[1][0] + vector.z * matrix.m[2][0] + matrix.m[3][0];
	float y = vector.x * matrix.m[0][1] + vector.y * matrix.m[1][1] + vector.z * matrix.m[2][1] + matrix.m[3][1];
	float z = vector.x * matrix.m[0][2] + vector.y * matrix.m[1][2] + vector.z * matrix.m[2][2] + matrix.m[3][2];
	float w = vector.x * matrix.m[0][3] + vector.y * matrix.m[1][3] + vector.z * matrix.m[2][3] + matrix.m[3][3];

	if (w != 0.0f) {
		x /= w;
		y /= w;
		z /= w;
	}

	return { x, y, z };
}
Matrix4x4 MakeViewportMatrix(float left, float top, float width, float height, float minDepth, float maxDepth) {
	Matrix4x4 mat = {};

	float halfWidth = width * 0.5f;
	float halfHeight = height * 0.5f;
	float depthRange = maxDepth - minDepth;

	mat.m[0][0] = halfWidth;
	mat.m[1][1] = -halfHeight; // Y軸が上から下へ向かう場合
	mat.m[2][2] = depthRange;
	mat.m[3][0] = left + halfWidth;
	mat.m[3][1] = top + halfHeight;
	mat.m[3][2] = minDepth;
	mat.m[3][3] = 1.0f;

	return mat;
}
// x軸回転行列
Matrix4x4 MakeRoteXMatrix(float radian) {
	Matrix4x4 result = {
		1,0,0,0,
		0,cosf(radian),sinf(radian),0,
		0,-sinf(radian),cosf(radian),0,
		0,0,0,1,
	};
	return result;
}
// Y軸回転行列
Matrix4x4 MakeRotateYMatrix(float radian) {
	Matrix4x4 result = {
		cosf(radian),0,-sinf(radian),0,
		0,1,0,0,
		sinf(radian),0,cosf(radian),0,
		0,0,0,1,
	};
	return result;
}
// Z軸回転行列
Matrix4x4 MakeRotateZMatrix(float radian) {
	Matrix4x4 result = {
		cosf(radian),sinf(radian),0,0,
		-sinf(radian),cosf(radian),0,0,
		0,0,1,0,
		0,0,0,1,
	};
	return result;
}
// 平行移動行列
Matrix4x4 MakeTranslateMatrix(const Vector3& translate) {
	Matrix4x4 result = {
	  1, 0, 0, 0,
	  0, 1, 0, 0,
	  0, 0, 1, 0,
	 translate.x, translate.y, translate.z, 1
	};
	return result;
}
Matrix4x4 MakeAffineMatrix(const Vector3& scale, const Vector3& rotate, const Vector3& translate) {
	Matrix4x4 scaleMatrix = {
		scale.x, 0, 0, 0,
		0, scale.y, 0, 0,
		0, 0, scale.z, 0,
		0, 0, 0, 1
	};
	Matrix4x4 rotateXMatrix = MakeRoteXMatrix(rotate.x);
	Matrix4x4 rotateYMatrix = MakeRotateYMatrix(rotate.y);
	Matrix4x4 rotateZMatrix = MakeRotateZMatrix(rotate.z);
	Matrix4x4 rotateMatrix = Multiply(Multiply(rotateXMatrix, rotateYMatrix), rotateZMatrix);
	Matrix4x4 translateMatrix = MakeTranslateMatrix(translate);
	return Multiply(Multiply(scaleMatrix, rotateMatrix), translateMatrix);
}
Matrix4x4 MakePerspectiveFovMatrix(float fovY, float aspectRatio, float nearClip, float farClip) {
	Matrix4x4 result = {};

	float f = 1.0f / tanf(fovY / 2.0f);

	result.m[0][0] = f / aspectRatio;
	result.m[1][1] = f;
	result.m[2][2] = farClip / (farClip - nearClip);
	result.m[2][3] = 1.0f;
	result.m[3][2] = -nearClip * farClip / (farClip - nearClip);
	result.m[3][3] = 0.0f;

	return result;
}
Vector3 Cross(const Vector3& v1, const Vector3& v2) {
	Vector3 result;
	result.x = v1.y * v2.z - v1.z * v2.y;
	result.y = v1.z * v2.x - v1.x * v2.z;
	result.z = v1.x * v2.y - v1.y * v2.x;
	return result;
}
Matrix4x4 MakeLookAtMatrix(const Vector3& eye, const Vector3& target, const Vector3& up) {
	Vector3 zAxis = {
	eye.x - target.x,
	eye.y - target.y,
	eye.z - target.z
	};

	// 正規化
	float lengthZ = sqrtf(zAxis.x * zAxis.x + zAxis.y * zAxis.y + zAxis.z * zAxis.z);
	zAxis = { zAxis.x / lengthZ, zAxis.y / lengthZ, zAxis.z / lengthZ };

	// X軸 = Up × Z
	Vector3 xAxis = Cross(up, zAxis);
	float lengthX = sqrtf(xAxis.x * xAxis.x + xAxis.y * xAxis.y + xAxis.z * xAxis.z);
	xAxis = { xAxis.x / lengthX, xAxis.y / lengthX, xAxis.z / lengthX };

	// Y軸 = Z × X
	Vector3 yAxis = Cross(zAxis, xAxis);

	Matrix4x4 view{};
	view.m[0][0] = xAxis.x;
	view.m[1][0] = xAxis.y;
	view.m[2][0] = xAxis.z;
	view.m[3][0] = -(xAxis.x * eye.x + xAxis.y * eye.y + xAxis.z * eye.z);

	view.m[0][1] = yAxis.x;
	view.m[1][1] = yAxis.y;
	view.m[2][1] = yAxis.z;
	view.m[3][1] = -(yAxis.x * eye.x + yAxis.y * eye.y + yAxis.z * eye.z);

	view.m[0][2] = zAxis.x;
	view.m[1][2] = zAxis.y;
	view.m[2][2] = zAxis.z;
	view.m[3][2] = -(zAxis.x * eye.x + zAxis.y * eye.y + zAxis.z * eye.z);

	view.m[0][3] = 0.0f;
	view.m[1][3] = 0.0f;
	view.m[2][3] = 0.0f;
	view.m[3][3] = 1.0f;

	return view;
}
void DrawGrid(const Matrix4x4& viewProjectionMatrix, const Matrix4x4& viewportMatrix) {
	const float kGridHalfWidth = 2.0f;
	const uint32_t kSubdivision = 10;
	const float kGridEvery = (kGridHalfWidth * 2.0f) / float(kSubdivision);

	// X方向の線
	for (uint32_t xIndex = 0; xIndex <= kSubdivision; ++xIndex) {
		float x = -kGridHalfWidth + kGridEvery * xIndex;
		Vector3 worldStart = { x, 0.0f, -kGridHalfWidth };
		Vector3 worldEnd = { x, 0.0f,  kGridHalfWidth };

		Vector3 clipStart = TransformWithW(worldStart, viewProjectionMatrix);
		Vector3 clipEnd = TransformWithW(worldEnd, viewProjectionMatrix);

		Vector3 screenStart = Transform(clipStart, viewportMatrix);
		Vector3 screenEnd = Transform(clipEnd, viewportMatrix);

		uint32_t color = (fabsf(x) < 0.001f) ? 0x000000FF : 0xAAAAAAFF;
		Novice::DrawLine(int(screenStart.x + 0.5f), int(screenStart.y + 0.5f),
			int(screenEnd.x + 0.5f), int(screenEnd.y + 0.5f), color);
	}

	// Z方向の線
	for (uint32_t zIndex = 0; zIndex <= kSubdivision; ++zIndex) {
		float z = -kGridHalfWidth + kGridEvery * zIndex;
		Vector3 worldStart = { -kGridHalfWidth, 0.0f, z };
		Vector3 worldEnd = { kGridHalfWidth, 0.0f, z };

		Vector3 clipStart = TransformWithW(worldStart, viewProjectionMatrix);
		Vector3 clipEnd = TransformWithW(worldEnd, viewProjectionMatrix);

		Vector3 screenStart = Transform(clipStart, viewportMatrix);
		Vector3 screenEnd = Transform(clipEnd, viewportMatrix);

		uint32_t color = (fabsf(z) < 0.001f) ? 0x000000FF : 0xAAAAAAFF;
		Novice::DrawLine(int(screenStart.x + 0.5f), int(screenStart.y + 0.5f),
			int(screenEnd.x + 0.5f), int(screenEnd.y + 0.5f), color);
	}
}
void DrawSphere(const Sphere& sphere, const Matrix4x4& viewProjectionMatrix, const Matrix4x4& viewportMatrix, uint32_t color) {
	const uint32_t kSubdivision = 16;
	const float kLonEvery = 2.0f * float(M_PI) / float(kSubdivision);
	const float kLatEvery = float(M_PI) / float(kSubdivision);

	for (uint32_t latIndex = 0; latIndex < kSubdivision; ++latIndex) {
		float lat = -float(M_PI) / 2.0f + kLatEvery * (latIndex + 0.5f);

		for (uint32_t lonIndex = 0; lonIndex < kSubdivision; ++lonIndex) {
			float lon = lonIndex * kLonEvery;

			// ワールド座標での点 a, b, c を計算
			Vector3 a = {
				sphere.center.x + sphere.radius * cosf(lat) * cosf(lon),
				sphere.center.y + sphere.radius * sinf(lat),
				sphere.center.z + sphere.radius * cosf(lat) * sinf(lon)
			};

			Vector3 b = {
				sphere.center.x + sphere.radius * cosf(lat + kLatEvery) * cosf(lon),
				sphere.center.y + sphere.radius * sinf(lat + kLatEvery),
				sphere.center.z + sphere.radius * cosf(lat + kLatEvery) * sinf(lon)
			};

			Vector3 c = {
				sphere.center.x + sphere.radius * cosf(lat) * cosf(lon + kLonEvery),
				sphere.center.y + sphere.radius * sinf(lat),
				sphere.center.z + sphere.radius * cosf(lat) * sinf(lon + kLonEvery)
			};

			// ビュープロジェクション → ビューポート変換まで
			Vector3 screenA = Transform(TransformWithW(a, viewProjectionMatrix), viewportMatrix);
			Vector3 screenB = Transform(TransformWithW(b, viewProjectionMatrix), viewportMatrix);
			Vector3 screenC = Transform(TransformWithW(c, viewProjectionMatrix), viewportMatrix);

			// 線を描画
			Novice::DrawLine(int(screenA.x), int(screenA.y), int(screenB.x), int(screenB.y), color);
			Novice::DrawLine(int(screenA.x), int(screenA.y), int(screenC.x), int(screenC.y), color);
		}
	}
}
Matrix4x4 Inverse(const Matrix4x4& m) {
	Matrix4x4 result = {};

	// 4x4行列の行列式を計算
	float det = 0.0f;
	for (int col = 0; col < 4; col++) {
		int sign = (col % 2 == 0) ? 1 : -1;
		det += sign * m.m[0][col] * Minor(m, 0, col);
	}

	// 行列式が0の場合は逆行列が存在しない
	if (det == 0.0f) {
		return result;
	}

	float invDet = 1.0f / det;

	// 各要素の計算
	for (int i = 0; i < 4; i++) {
		for (int j = 0; j < 4; j++) {
			int sign = ((i + j) % 2 == 0) ? 1 : -1;
			result.m[j][i] = sign * Minor(m, i, j) * invDet;
		}
	}

	return result;
}
Vector3 Project(const Vector3& v1, const Vector3& v2) {
	// v2の大きさを求める
	float length = sqrt(v2.x * v2.x + v2.y * v2.y + v2.z * v2.z);
	// 正規化ベクトルを求める
	Vector3 unitV2 = { v2.x / length, v2.y / length, v2.z / length };
	// 内積を求める
	float dotProduct = v1.x * unitV2.x + v1.y * unitV2.y + v1.z * unitV2.z;
	// 投影ベクトルを求める
	Vector3 projection = { unitV2.x * dotProduct, unitV2.y * dotProduct, unitV2.z * dotProduct };
	return projection;
}
Vector3 Lerp(const Vector3& v1, const Vector3& v2, float t) {
	return {
		v1.x + (v2.x - v1.x) * t,
		v1.y + (v2.y - v1.y) * t,
		v1.z + (v2.z - v1.z) * t
	};
}
inline Vector4 TransformVector4(const Vector4& v, const Matrix4x4& m)
{
	Vector4 r;
	r.x = v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0] + v.w * m.m[3][0];
	r.y = v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1] + v.w * m.m[3][1];
	r.z = v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2] + v.w * m.m[3][2];
	r.w = v.x * m.m[0][3] + v.y * m.m[1][3] + v.z * m.m[2][3] + v.w * m.m[3][3];
	return r;
}
void DrawBezister(const Vector3& controlPoint0, const Vector3& controlPoint1, const Vector3& controlPoint2,
	const Matrix4x4& viewProjectionMatrix, const Matrix4x4& viewportMatrix, uint32_t color)
{
	// 描画を滑らかにする分割数
	constexpr int kSegments = 64;

	// ── 2次ベジエ評価関数 ─────────────────────
	auto Bezier = [](const Vector3& p0, const Vector3& p1, const Vector3& p2, float t) -> Vector3
		{
			float u = 1.0f - t;
			float tt = t * t;
			float uu = u * u;

			return {
				uu * p0.x + 2.0f * u * t * p1.x + tt * p2.x,
				uu * p0.y + 2.0f * u * t * p1.y + tt * p2.y,
				uu * p0.z + 2.0f * u * t * p1.z + tt * p2.z
			};
		};

	Vector2 prevScreen{};
	bool    hasPrev = false;

	for (int i = 0; i <= kSegments; ++i)
	{
		float   t = static_cast<float>(i) / kSegments;
		Vector3 world = Bezier(controlPoint0, controlPoint1, controlPoint2, t);

		// ワールド → クリップ
		Vector4 clip = TransformVector4(Vector4{ world.x, world.y, world.z, 1.0f }, viewProjectionMatrix);
		if (clip.w == 0.0f) { continue; }                  // w = 0 なら無効

		// 透視除算で NDC
		Vector3 ndc{ clip.x / clip.w, clip.y / clip.w, clip.z / clip.w };

		// NDC → スクリーン
		Vector4 screen4 = TransformVector4(Vector4{ ndc.x, ndc.y, ndc.z, 1.0f }, viewportMatrix);
		Vector2 curScreen{ screen4.x, screen4.y };

		// 線分を描く
		if (hasPrev)
		{
			Novice::DrawLine(static_cast<int>(prevScreen.x), static_cast<int>(prevScreen.y),
				static_cast<int>(curScreen.x), static_cast<int>(curScreen.y), color);
		}
		prevScreen = curScreen;
		hasPrev = true;


	}
}
Matrix4x4 MakeScaleMatrix(const Vector3& scale) {
	Matrix4x4 result = {
		scale.x, 0.0f,   0.0f,   0.0f,
		0.0f,   scale.y, 0.0f,   0.0f,
		0.0f,   0.0f,   scale.z, 0.0f,
		0.0f,   0.0f,   0.0f,    1.0f
	};
	return result;
}
void DrawLine3D(const Vector3& p0, const Vector3& p1,
	const Matrix4x4& viewProjectionMatrix,
	const Matrix4x4& viewportMatrix,
	uint32_t color)
{
	Vector3 clipStart = TransformWithW(p0, viewProjectionMatrix);
	Vector3 clipEnd = TransformWithW(p1, viewProjectionMatrix);

	Vector3 screenStart = Transform(clipStart, viewportMatrix);
	Vector3 screenEnd = Transform(clipEnd, viewportMatrix);

	Novice::DrawLine(
		int(screenStart.x), int(screenStart.y),
		int(screenEnd.x), int(screenEnd.y), color);
}
constexpr float kDeg2Rad = 3.14159265359f / 180.0f;   // 追加

Matrix4x4 MakeRotationMatrix(const Vector3& rotate) {
	float cosX = cosf(rotate.x), sinX = sinf(rotate.x);
	float cosY = cosf(rotate.y), sinY = sinf(rotate.y);
	float cosZ = cosf(rotate.z), sinZ = sinf(rotate.z);

	Matrix4x4 m{};

	m.m[0][0] = cosY * cosZ;
	m.m[0][1] = cosY * sinZ;
	m.m[0][2] = -sinY;
	m.m[0][3] = 0.0f;

	m.m[1][0] = sinX * sinY * cosZ - cosX * sinZ;
	m.m[1][1] = sinX * sinY * sinZ + cosX * cosZ;
	m.m[1][2] = sinX * cosY;
	m.m[1][3] = 0.0f;

	m.m[2][0] = cosX * sinY * cosZ + sinX * sinZ;
	m.m[2][1] = cosX * sinY * sinZ - sinX * cosZ;
	m.m[2][2] = cosX * cosY;
	m.m[2][3] = 0.0f;

	m.m[3][0] = 0.0f;
	m.m[3][1] = 0.0f;
	m.m[3][2] = 0.0f;
	m.m[3][3] = 1.0f;

	return m;
}

float Length(const Vector3& v) {
	return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

Vector3 Normalize(const Vector3& v) {
	float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
	if (len == 0.0f) {
		return { 0.0f, 0.0f, 0.0f };  // 長さ0のベクトルならゼロベクトルを返す
	}
	return { v.x / len, v.y / len, v.z / len };
}

// --- 平面を表す構造体 ---
struct Plane {
	Vector3 normal;   // 法線（単位ベクトル）
	float distance;   // 原点からの距離（平面方程式用）
};

void DrawPlaneRect(const Plane& plane, const Matrix4x4& viewProj, const Matrix4x4& viewport) {
	// 平面上の基準点を算出（距離 d から）
	Vector3 point = plane.normal * -plane.distance;

	// 法線に垂直な2軸を作る（交差方向）
	Vector3 tangent = Normalize(Cross(plane.normal, { 0.0f, 1.0f, 0.0f }));
	if (Length(tangent) < 0.001f) {
		tangent = Normalize(Cross(plane.normal, { 1.0f, 0.0f, 0.0f }));
	}
	Vector3 bitangent = Normalize(Cross(plane.normal, tangent));

	float size = 1.5f;

	// 4頂点
	Vector3 p0 = point + tangent * size + bitangent * size;
	Vector3 p1 = point - tangent * size + bitangent * size;
	Vector3 p2 = point - tangent * size - bitangent * size;
	Vector3 p3 = point + tangent * size - bitangent * size;

	// スクリーン変換して線描画
	DrawLine3D(p0, p1, viewProj, viewport, 0xFFFFFFFF);
	DrawLine3D(p1, p2, viewProj, viewport, 0xFFFFFFFF);
	DrawLine3D(p2, p3, viewProj, viewport, 0xFFFFFFFF);
	DrawLine3D(p3, p0, viewProj, viewport, 0xFFFFFFFF);
}

// ボールの状態を更新する
void UpdateBall(Ball& ball, float deltaTime) {
	// 加速度 → 速度
	ball.velocity += ball.acceleration * deltaTime;

	// 速度 → 位置
	ball.position += ball.velocity * deltaTime;
}

float Dot(const Vector3& a, const Vector3& b) {
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

bool IsCollision(const Sphere& sphere, const Plane& plane) {
	// 平面との符号付き距離 = dot(n, p) + d
	float distance = Dot(plane.normal, sphere.center) + plane.distance;

	// 距離が半径以下なら衝突している
	return distance < sphere.radius;
}

Vector3 Reflect(const Vector3& input, const Vector3& normal) {
	return input - normal * (2.0f * Dot(input, normal));
}



struct Segment {
	Vector3 origin; // 始点
	Vector3 diff;   // 終点 - 始点（方向）
};

struct Capsule {
	Segment segment;
	float radius;
};

bool IntersectCapsulePlane(const Capsule& capsule, const Plane& plane, Vector3& outHitPoint) {
	// 線分の両端の距離
	Vector3 p0 = capsule.segment.origin;
	Vector3 p1 = capsule.segment.origin + capsule.segment.diff;

	float d0 = Dot(plane.normal, p0) + plane.distance;
	float d1 = Dot(plane.normal, p1) + plane.distance;

	// どちらも同じ側なら交差していない
	if (d0 * d1 > 0.0f) {
		return false;
	}

	// 線分と平面の交点を求める（t は 0～1 の範囲）
	float t = d0 / (d0 - d1);
	t = std::clamp(t, 0.0f, 1.0f);

	// 衝突点を出力
	outHitPoint = p0 + capsule.segment.diff * t;

	// 距離が radius 以下かどうか
	float dist = std::fabs(Dot(plane.normal, outHitPoint) + plane.distance);
	return dist <= capsule.radius;
}


// Windowsアプリでのエントリーポイント(main関数)
int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int) {

	// ライブラリの初期化
	Novice::Initialize(kWindowTitle, 1280, 720);

	// キー入力結果を受け取る箱
	char keys[256] = { 0 };
	char preKeys[256] = { 0 };

	// カメラ
	Vector3 cameraTranslate{ 0.0f,1.9f,-6.49f };
	Vector3 cameraRotate{ 0.26f,0.0f,0.0f };

	// --- 平面の初期化 ---
	Plane plane;
	plane.normal = Normalize({ -0.2f, 0.9f, -0.3f });  // 単位法線ベクトル
	plane.distance = 0.0f;  // 平面が原点を通る（ax+by+cz+d=0のd部分）

	// --- ボールの初期化 ---
	Ball ball{};
	ball.position = { 0.8f, 1.2f, 0.3f };
	ball.velocity = { 0.0f, 0.0f, 0.0f };
	ball.acceleration = { 0.0f, -9.8f, 0.0f };  // 重力加速度
	ball.mass = 2.0f;
	ball.radius = 0.05f;
	ball.color = 0xFFFFFFFF;  // WHITE

	bool isRunning = false;  // Startボタンで落下開始
	float deltaTime = 1.0f / 60.0f;  // 固定フレーム
	float e = 0.8f;

	// ウィンドウの×ボタンが押されるまでループ
	while (Novice::ProcessMessage() == 0) {
		// フレームの開始
		Novice::BeginFrame();

		// キー入力を受け取る
		memcpy(preKeys, keys, 256);
		Novice::GetHitKeyStateAll(keys);

		///
		/// ↓更新処理ここから
		///

		// グリッド
		Matrix4x4 gridWorldMatrix = MakeAffineMatrix({ 1.0f,1.0f,1.0f }, { 0.0f,0.0f,0.0f }, { 0.0f,0.0f,0.0f });
		Matrix4x4 cameraRotationMatrix = Multiply(Multiply(MakeRoteXMatrix(cameraRotate.x), MakeRotateYMatrix(cameraRotate.y)), MakeRotateZMatrix(cameraRotate.z));
		Matrix4x4 cameraMatrix = Multiply(cameraRotationMatrix, MakeAffineMatrix({ 1.0f,1.0f,1.0f }, { 0.0f,0.0f,0.0f }, cameraTranslate));
		Matrix4x4 viewMatrix = Inverse(cameraMatrix);
		Matrix4x4 projectionMatrix = MakePerspectiveFovMatrix(0.45f, float(kWindowWidth) / float(kWindowHeight), 0.1f, 100.0f);
		Matrix4x4 viewportMatrix = MakeViewportMatrix(0, 0, float(kWindowWidth), float(kWindowHeight), 0.0f, 1.0f);
		Matrix4x4 worldViewProjectionMatrix = Multiply(gridWorldMatrix, Multiply(viewMatrix, projectionMatrix));
		Matrix4x4 viewProjection = Multiply(viewMatrix, projectionMatrix);
		
		if (isRunning) {
			UpdateBall(ball, deltaTime);

			Vector3 prevPos = ball.position;
			UpdateBall(ball, deltaTime); // 落下で位置が進む

			Vector3 hitPoint;
			Capsule capsule = { {prevPos, ball.position - prevPos}, ball.radius };

			if (IntersectCapsulePlane(capsule, plane, hitPoint)) {
				// 衝突点に補正
				ball.position = hitPoint;

				// 反射処理（反発係数あり）
				Vector3 reflected = Reflect(ball.velocity, plane.normal);
				Vector3 normalComp = Project(reflected, plane.normal);
				Vector3 tangentComp = reflected - normalComp;
				ball.velocity = (normalComp * e + tangentComp)/2.0f;
			}
		}


		///
		/// ↑更新処理ここまで
		///

		///
		/// ↓描画処理ここから
		///

		ImGui::Begin("Window");
		

		if (!isRunning && ImGui::Button("Start")) {
			isRunning = true;
		}

		

		ImGui::End();

		DrawGrid(worldViewProjectionMatrix, viewportMatrix);

		Sphere ballSphere{ ball.position, ball.radius };
		DrawSphere(ballSphere, viewProjection, viewportMatrix, ball.color);
		DrawPlaneRect(plane, viewProjection, viewportMatrix);

		///
		/// ↑描画処理ここまで
		///

		// フレームの終了
		Novice::EndFrame();

		// ESCキーが押されたらループを抜ける
		if (preKeys[DIK_ESCAPE] == 0 && keys[DIK_ESCAPE] != 0) {
			break;
		}
	}

	// ライブラリの終了
	Novice::Finalize();
	return 0;
}
