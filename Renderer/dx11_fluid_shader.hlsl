cbuffer FluidConstants : register(b0)
{
	matrix ContainerWorld;
	matrix InvContainerWorld;
	matrix View;
	matrix InvView;
	matrix Projection;
	matrix LightView;
	matrix LightProjection;
	float4 CameraEyeNear;     // xyz = Eye, w = Near
	float4 CameraForwardFar;  // xyz = Forward, w = Far
	float4 ProjScaleViewport; // x = xScale, y = yScale, z = Width, w = Height
	float4 LightDirAmbient;   // xyz = LightDir (to scene), w = Ambient
	float4 LightColorTime;    // xyz = LightColor, w = Time
	float4 BoundsMinRadius;   // xyz = BoundsMin, w = ParticleRadius
	float4 BoundsMaxVolNorm;  // xyz = BoundsMax, w = ThicknessVolumeNorm
	float4 AbsorptionParams;  // xyz = AbsorptionCoeff, w = AbsorptionScale
	float4 RenderParams;      // x = RefractionStrength, y = FoamIntensity, z = CausticsIntensity, w = FilterDir (0=H,1=V)
	float4 FilterParams;      // x = FilterWorldRadius, y = ThresholdScale, z = BlurSigma, w = Unused
};

struct PackedFluidParticle
{
	float3 Position;
	uint PackedAttr;
};

StructuredBuffer<PackedFluidParticle> Particles : register(t0);
Texture2D<float> SceneDepthTex : register(t1);
Texture2D<float4> SceneColorTex : register(t2);
Texture2D<float> FluidDepthTex : register(t3);
Texture2D<float2> FluidThickFoamTex : register(t4);
Texture2D<float> ShadowMapTex : register(t5);

SamplerState LinearClampSampler : register(s0);
SamplerComparisonState ShadowCmpSampler : register(s1);

struct FullscreenVSOut
{
	float4 Pos : SV_POSITION;
	float2 UV : TEXCOORD0;
};

struct ParticleVSOut
{
	float4 Pos : SV_POSITION;
	float2 QuadUV : TEXCOORD0;
	float CenterEyeZ : TEXCOORD1;
	float Radius : TEXCOORD2;
	float Foam : TEXCOORD3;
	float DensityRatio : TEXCOORD4;
};

static const float2 kQuadCorners[6] =
{
	float2(-1.0f, -1.0f),
	float2( 1.0f, -1.0f),
	float2( 1.0f,  1.0f),
	float2(-1.0f, -1.0f),
	float2( 1.0f,  1.0f),
	float2(-1.0f,  1.0f),
};

FullscreenVSOut FullscreenVS(uint vertexId : SV_VertexID)
{
	FullscreenVSOut o;
	o.UV = float2((vertexId << 1) & 2, vertexId & 2);
	o.Pos = float4(o.UV.x * 2.0f - 1.0f, 1.0f - o.UV.y * 2.0f, 0.0f, 1.0f);
	return o;
}

float LinearizeSceneDepth(float ndcZ)
{
	float nearP = CameraEyeNear.w;
	float farP = CameraForwardFar.w;
	return (nearP * farP) / max(farP - ndcZ * (farP - nearP), 1.0e-5f);
}

float EyeZToNdcZ(float eyeZ)
{
	float nearP = CameraEyeNear.w;
	float farP = CameraForwardFar.w;
	float a = farP / (farP - nearP);
	float b = (-nearP * farP) / (farP - nearP);
	return a + b / max(eyeZ, nearP);
}

float3 ReconstructViewPos(float2 uv, float eyeZ)
{
	float2 ndc = float2(uv.x * 2.0f - 1.0f, 1.0f - uv.y * 2.0f);
	return float3(ndc.x * eyeZ / ProjScaleViewport.x, ndc.y * eyeZ / ProjScaleViewport.y, eyeZ);
}

// ============================================================================
// Procedural Studio & Sky Environment
// ============================================================================
float3 SampleStudioEnvironment(float3 dir)
{
	float3 d = normalize(dir);
	float3 toSun = normalize(-LightDirAmbient.xyz);
	float y = d.y;

	// High-contrast dark studio interior with bright cool horizon band
	float3 nadir = float3(0.018f, 0.036f, 0.068f);
	float3 darkCeiling = float3(0.048f, 0.088f, 0.148f);
	float3 horizonBand = float3(0.44f, 0.62f, 0.78f);
	float horizonGlow = exp(-pow((y - 0.12f) * 4.2f, 2.0f));
	float3 env = y >= 0.0f
		? lerp(float3(0.09f, 0.16f, 0.25f), darkCeiling, pow(saturate(y), 0.55f))
		: lerp(float3(0.06f, 0.11f, 0.18f), nadir, pow(saturate(-y), 0.60f));
	env += horizonBand * (horizonGlow * 0.75f);

	// Dual overhead studio softbox strips for crisp wave-slope readability
	float strip1 = exp(-pow((d.y - 0.72f) * 5.2f, 2.0f)) * exp(-pow((d.z + 0.18f) * 2.4f, 2.0f));
	float strip2 = exp(-pow((d.y - 0.42f) * 6.0f, 2.0f)) * exp(-pow((d.x - 0.48f) * 2.6f, 2.0f));
	env += float3(0.96f, 1.00f, 1.06f) * (strip1 * 1.20f);
	env += float3(0.70f, 0.85f, 0.98f) * (strip2 * 0.72f);

	// Directional key light specular lobe
	float sunDot = saturate(dot(d, toSun));
	env += LightColorTime.xyz * (pow(sunDot, 36.0f) * 1.40f + pow(sunDot, 6.0f) * 0.34f);
	return env;
}

float4 BackdropPS(FullscreenVSOut input) : SV_Target
{
	float3 viewDir = normalize(ReconstructViewPos(input.UV, 1.0f));
	float3 worldDir = normalize(mul(float4(viewDir, 0.0f), InvView).xyz);

	// Deep midnight-navy studio backdrop for clear fluid silhouette contrast
	float t = saturate(worldDir.y * 0.55f + 0.45f);
	float3 bottomCol = float3(0.010f, 0.020f, 0.040f);
	float3 midCol = float3(0.018f, 0.036f, 0.068f);
	float3 topCol = float3(0.008f, 0.020f, 0.044f);
	float3 col = t < 0.5f ? lerp(bottomCol, midCol, t * 2.0f) : lerp(midCol, topCol, (t - 0.5f) * 2.0f);

	float2 centered = input.UV * 2.0f - 1.0f;
	float vignette = saturate(1.0f - dot(centered, centered) * 0.30f);
	col *= (0.65f + 0.35f * vignette);
	return float4(col, 1.0f);
}

// ============================================================================
// Pass 1 & Pass 2: Particle Sphere Impostor Vertex & Pixel Shaders
// ============================================================================
ParticleVSOut ParticleVS(uint vertexId : SV_VertexID, uint instanceId : SV_InstanceID)
{
	ParticleVSOut o = (ParticleVSOut)0;
	PackedFluidParticle p = Particles[instanceId];
	float foam = (float)(p.PackedAttr & 0xffffu) / 65535.0f;
	float densityRatio = (float)((p.PackedAttr >> 16) & 0xffffu) * (2.0f / 65535.0f);

	float4 worldPos = mul(float4(p.Position, 1.0f), ContainerWorld);
	float4 viewPos = mul(worldPos, View);

	float baseRadius = BoundsMinRadius.w;
	// Isolated spray droplets render slightly smaller and crisper than continuous bulk fluid
	float sprayScale = lerp(0.56f, 1.14f, saturate(densityRatio / 0.34f));
	float radius = baseRadius * sprayScale;

	if (viewPos.z <= CameraEyeNear.w + radius * 0.5f)
	{
		o.Pos = float4(0.0f, 0.0f, -2.0f, 1.0f);
		return o;
	}

	float2 corner = kQuadCorners[vertexId];
	float pad = 1.12f;
	float3 quadViewPos = viewPos.xyz + float3(corner.x * radius * pad, corner.y * radius * pad, 0.0f);
	o.Pos = mul(float4(quadViewPos, 1.0f), Projection);
	o.QuadUV = corner * pad;
	o.CenterEyeZ = viewPos.z;
	o.Radius = radius;
	o.Foam = foam;
	o.DensityRatio = densityRatio;
	return o;
}

struct DepthPSOut
{
	float EyeZ : SV_Target0;
	float Depth : SV_Depth;
};

DepthPSOut ParticleDepthPS(ParticleVSOut input)
{
	float r2 = dot(input.QuadUV, input.QuadUV);
	if (r2 > 1.0f)
	{
		discard;
	}
	float nz = sqrt(1.0f - r2);
	float sphereEyeZ = input.CenterEyeZ - nz * input.Radius;
	if (sphereEyeZ <= CameraEyeNear.w)
	{
		discard;
	}
	float ndcZ = EyeZToNdcZ(sphereEyeZ);
	float sceneNdcZ = SceneDepthTex.Load(int3(int2(input.Pos.xy), 0));
	if (ndcZ >= sceneNdcZ)
	{
		discard;
	}

	DepthPSOut o;
	o.EyeZ = sphereEyeZ;
	o.Depth = ndcZ;
	return o;
}

float2 ParticleThickFoamPS(ParticleVSOut input) : SV_Target0
{
	float r2 = dot(input.QuadUV, input.QuadUV);
	if (r2 > 1.0f)
	{
		discard;
	}
	float nz = sqrt(1.0f - r2);
	float sphereEyeZ = input.CenterEyeZ - nz * input.Radius;
	if (sphereEyeZ <= CameraEyeNear.w)
	{
		discard;
	}
	float ndcZ = EyeZToNdcZ(sphereEyeZ);
	float sceneNdcZ = SceneDepthTex.Load(int3(int2(input.Pos.xy), 0));
	if (ndcZ >= sceneNdcZ)
	{
		discard;
	}

	// Analytically normalized optical chord thickness in meters
	float radiusRatio = BoundsMinRadius.w / max(input.Radius, 1.0e-4f);
	float chord = 2.0f * nz * input.Radius * BoundsMaxVolNorm.w * (radiusRatio * radiusRatio * radiusRatio);
	return float2(chord, 0.0f);
}

// ============================================================================
// Pass 3: Narrow-Range Separable Depth Filter (Truong & Yuksel 2018)
// ============================================================================
float NarrowRangeDepthPS(FullscreenVSOut input) : SV_Target0
{
	int2 coord = int2(input.Pos.xy);
	int width = (int)ProjScaleViewport.z;
	int height = (int)ProjScaleViewport.w;
	float centerZ = FluidDepthTex.Load(int3(coord, 0));
	if (centerZ > 1.0e5f)
	{
		return 1.0e6f;
	}

	float radiusWorld = FilterParams.x;
	float projPixels = radiusWorld * ProjScaleViewport.y * (0.5f * ProjScaleViewport.w) / max(centerZ, 0.25f);
	int kernelRadius = clamp((int)round(projPixels), 3, 16);

	float threshold = BoundsMinRadius.w * FilterParams.y;
	float mu = BoundsMinRadius.w * 0.85f;
	float lower = centerZ - threshold;
	float upperPos = centerZ + threshold;
	float upperNeg = centerZ + threshold;
	float sigma = max((float)kernelRadius * 0.56f, 1.2f);
	float invTwoSigmaSq = 1.0f / (2.0f * sigma * sigma);
	int2 stepDir = RenderParams.w < 0.5f ? int2(1, 0) : int2(0, 1);

	float sumZ = centerZ;
	float sumW = 1.0f;

	[loop]
	for (int d = 1; d <= kernelRadius; ++d)
	{
		float spatialW = exp(-((float)(d * d)) * invTwoSigmaSq);

		int2 cPos = clamp(coord + stepDir * d, int2(0, 0), int2(width - 1, height - 1));
		float zPos = FluidDepthTex.Load(int3(cPos, 0));
		if (zPos < 1.0e5f)
		{
			if (zPos >= lower && zPos <= upperPos)
			{
				sumZ += zPos * spatialW;
				sumW += spatialW;
				upperPos = max(upperPos, zPos + mu);
			}
			else if (zPos > upperPos)
			{
				sumZ += upperPos * (spatialW * 0.12f);
				sumW += (spatialW * 0.12f);
			}
		}

		int2 cNeg = clamp(coord - stepDir * d, int2(0, 0), int2(width - 1, height - 1));
		float zNeg = FluidDepthTex.Load(int3(cNeg, 0));
		if (zNeg < 1.0e5f)
		{
			if (zNeg >= lower && zNeg <= upperNeg)
			{
				sumZ += zNeg * spatialW;
				sumW += spatialW;
				upperNeg = max(upperNeg, zNeg + mu);
			}
			else if (zNeg > upperNeg)
			{
				sumZ += upperNeg * (spatialW * 0.12f);
				sumW += (spatialW * 0.12f);
			}
		}
	}

	return sumZ / max(sumW, 1.0e-5f);
}

// ============================================================================
// Pass 4: Separable Smooth for Optical Thickness
// ============================================================================
float2 BlurThickFoamPS(FullscreenVSOut input) : SV_Target0
{
	int2 coord = int2(input.Pos.xy);
	int width = (int)ProjScaleViewport.z;
	int height = (int)ProjScaleViewport.w;
	int2 stepDir = RenderParams.w < 0.5f ? int2(1, 0) : int2(0, 1);

	float2 center = FluidThickFoamTex.Load(int3(coord, 0));
	float sumThick = center.x;
	float sumThickW = 1.0f;

	[unroll]
	for (int d = 1; d <= 6; ++d)
	{
		float wt = exp(-((float)(d * d)) / 14.0f);
		int2 cp = clamp(coord + stepDir * d, int2(0, 0), int2(width - 1, height - 1));
		int2 cn = clamp(coord - stepDir * d, int2(0, 0), int2(width - 1, height - 1));
		float sp = FluidThickFoamTex.Load(int3(cp, 0)).x;
		float sn = FluidThickFoamTex.Load(int3(cn, 0)).x;
		sumThick += (sp + sn) * wt;
		sumThickW += 2.0f * wt;
	}
	return float2(sumThick / sumThickW, 0.0f);
}

// ============================================================================
// Subtle Capillary Micro-Ripples & Specular Helpers
// ============================================================================
float3 EvaluateCapillaryPerturb(float3 localPos, float time)
{
	float2 p = localPos.xz;
	float w1 = sin(p.x * 4.5f + p.y * 2.4f + time * 3.0f);
	float w2 = cos(p.x * -3.3f + p.y * 5.2f - time * 2.5f);
	float w3 = sin(p.x * 8.6f - p.y * 7.1f + time * 4.2f) * 0.45f;
	return float3(w1 + w3, 0.0f, w2 - w3) * 0.026f;
}

float SampleShadowWorld(float3 worldPos)
{
	float4 lp = mul(float4(worldPos, 1.0f), LightView);
	lp = mul(lp, LightProjection);
	float3 proj = lp.xyz / max(lp.w, 1.0e-5f);
	float2 uv = float2(proj.x * 0.5f + 0.5f, -proj.y * 0.5f + 0.5f);
	if (uv.x < 0.0f || uv.x > 1.0f || uv.y < 0.0f || uv.y > 1.0f || proj.z < 0.0f || proj.z > 1.0f)
	{
		return 1.0f;
	}
	return ShadowMapTex.SampleCmpLevelZero(ShadowCmpSampler, uv, proj.z - 0.002f);
}

float GGXSpecular(float3 N, float3 V, float3 L, float roughness)
{
	float3 H = normalize(V + L);
	float NdotH = saturate(dot(N, H));
	float NdotV = max(dot(N, V), 0.001f);
	float NdotL = saturate(dot(N, L));
	float a = roughness * roughness;
	float a2 = a * a;
	float denom = NdotH * NdotH * (a2 - 1.0f) + 1.0f;
	float D = a2 / (3.14159265f * denom * denom + 1.0e-6f);
	float k = (roughness + 1.0f) * (roughness + 1.0f) * 0.125f;
	float G = (NdotV / (NdotV * (1.0f - k) + k)) * (NdotL / (NdotL * (1.0f - k) + k));
	return (D * G) / max(4.0f * NdotV * NdotL + 0.001f, 0.001f);
}

// ============================================================================
// Pass 5: Final Physically-Based Water Composite
// ============================================================================
float4 FluidCompositePS(FullscreenVSOut input) : SV_Target0
{
	int2 coord = int2(input.Pos.xy);
	int width = (int)ProjScaleViewport.z;
	int height = (int)ProjScaleViewport.w;
	float2 invSize = float2(1.0f / ProjScaleViewport.z, 1.0f / ProjScaleViewport.w);
	float time = LightColorTime.w;
	float3 toLight = normalize(-LightDirAmbient.xyz);

	float fluidEyeZ = FluidDepthTex.Load(int3(coord, 0));
	float sceneNdcZ = SceneDepthTex.Load(int3(coord, 0));

	if (fluidEyeZ > 1.0e5f)
	{
		discard;
	}

	// Reconstruct fluid view-space position & edge-preserving smooth normal
	float3 pC = ReconstructViewPos(input.UV, fluidEyeZ);

	float zR = FluidDepthTex.Load(int3(min(coord + int2(1, 0), int2(width - 1, height - 1)), 0));
	float zL = FluidDepthTex.Load(int3(max(coord - int2(1, 0), int2(0, 0)), 0));
	float zB = FluidDepthTex.Load(int3(min(coord + int2(0, 1), int2(width - 1, height - 1)), 0));
	float zT = FluidDepthTex.Load(int3(max(coord - int2(0, 1), int2(0, 0)), 0));

	bool validR = zR < 1.0e5f;
	bool validL = zL < 1.0e5f;
	bool validB = zB < 1.0e5f;
	bool validT = zT < 1.0e5f;

	float3 ddxR = validR ? (ReconstructViewPos(input.UV + float2(invSize.x, 0.0f), zR) - pC) : float3(0.0f, 0.0f, 0.0f);
	float3 ddxL = validL ? (pC - ReconstructViewPos(input.UV - float2(invSize.x, 0.0f), zL)) : float3(0.0f, 0.0f, 0.0f);
	float3 ddx = float3(1.0f, 0.0f, 0.0f);
	if (validR && validL)
	{
		ddx = abs(ddxR.z) < abs(ddxL.z) ? ddxR : ddxL;
	}
	else if (validR)
	{
		ddx = ddxR;
	}
	else if (validL)
	{
		ddx = ddxL;
	}

	float3 ddyB = validB ? (ReconstructViewPos(input.UV + float2(0.0f, invSize.y), zB) - pC) : float3(0.0f, 0.0f, 0.0f);
	float3 ddyT = validT ? (pC - ReconstructViewPos(input.UV - float2(0.0f, invSize.y), zT)) : float3(0.0f, 0.0f, 0.0f);
	float3 ddy = float3(0.0f, -1.0f, 0.0f);
	if (validB && validT)
	{
		ddy = abs(ddyB.z) < abs(ddyT.z) ? ddyB : ddyT;
	}
	else if (validB)
	{
		ddy = ddyB;
	}
	else if (validT)
	{
		ddy = ddyT;
	}

	float3 nView = cross(ddx, ddy);
	float nLen = length(nView);
	nView = nLen > 1.0e-7f ? (nView / nLen) : float3(0.0f, 0.0f, -1.0f);
	if (dot(nView, -normalize(pC)) < 0.0f)
	{
		nView = -nView;
	}

	float3 worldPos = mul(float4(pC, 1.0f), InvView).xyz;
	float3 worldNormal = normalize(mul(float4(nView, 0.0f), InvView).xyz);
	float3 localPos = mul(float4(worldPos, 1.0f), InvContainerWorld).xyz;
	float3 localNormal = normalize(mul(float4(worldNormal, 0.0f), InvContainerWorld).xyz);

	// Smoothly flatten surface normal where water presses flush against flat glass tank walls,
	// and detect edge meniscus along the glass-waterline contact.
	float3 bmin = BoundsMinRadius.xyz;
	float3 bmax = BoundsMaxVolNorm.xyz;
	float wallSnapDist = BoundsMinRadius.w * 1.55f;
	float wallMask = 0.0f;
	float meniscusMask = 0.0f;

	float dMinX = abs(localPos.x - bmin.x);
	float dMaxX = abs(bmax.x - localPos.x);
	float dMinZ = abs(localPos.z - bmin.z);
	float dMaxZ = abs(bmax.z - localPos.z);
	float dMinY = abs(localPos.y - bmin.y);

	float3 wallNormal = localNormal;
	if (dMinX < wallSnapDist && localNormal.x < -0.35f)
	{
		float w = smoothstep(wallSnapDist, wallSnapDist * 0.25f, dMinX) * smoothstep(-0.35f, -0.72f, localNormal.x);
		wallNormal = normalize(lerp(wallNormal, float3(-1.0f, 0.0f, 0.0f), w * 0.78f));
		wallMask = max(wallMask, w);
	}
	if (dMaxX < wallSnapDist && localNormal.x > 0.35f)
	{
		float w = smoothstep(wallSnapDist, wallSnapDist * 0.25f, dMaxX) * smoothstep(0.35f, 0.72f, localNormal.x);
		wallNormal = normalize(lerp(wallNormal, float3(1.0f, 0.0f, 0.0f), w * 0.78f));
		wallMask = max(wallMask, w);
	}
	if (dMinZ < wallSnapDist && localNormal.z < -0.35f)
	{
		float w = smoothstep(wallSnapDist, wallSnapDist * 0.25f, dMinZ) * smoothstep(-0.35f, -0.72f, localNormal.z);
		wallNormal = normalize(lerp(wallNormal, float3(0.0f, 0.0f, -1.0f), w * 0.78f));
		wallMask = max(wallMask, w);
	}
	if (dMaxZ < wallSnapDist && localNormal.z > 0.35f)
	{
		float w = smoothstep(wallSnapDist, wallSnapDist * 0.25f, dMaxZ) * smoothstep(0.35f, 0.72f, localNormal.z);
		wallNormal = normalize(lerp(wallNormal, float3(0.0f, 0.0f, 1.0f), w * 0.78f));
		wallMask = max(wallMask, w);
	}
	if (dMinY < wallSnapDist && localNormal.y < -0.35f)
	{
		float w = smoothstep(wallSnapDist, wallSnapDist * 0.25f, dMinY) * smoothstep(-0.35f, -0.72f, localNormal.y);
		wallNormal = normalize(lerp(wallNormal, float3(0.0f, -1.0f, 0.0f), w * 0.78f));
		wallMask = max(wallMask, w);
	}

	// Capillary edge meniscus along the upper waterline where water touches glass panes
	float nearAnyWall = max(
		max(smoothstep(wallSnapDist * 1.65f, 0.0f, dMinX), smoothstep(wallSnapDist * 1.65f, 0.0f, dMaxX)),
		max(smoothstep(wallSnapDist * 1.65f, 0.0f, dMinZ), smoothstep(wallSnapDist * 1.65f, 0.0f, dMaxZ)));
	meniscusMask = nearAnyWall * smoothstep(0.08f, 0.42f, localNormal.y) * smoothstep(0.92f, 0.42f, localNormal.y);
	float nearBottomEdge = smoothstep(wallSnapDist * 1.5f, 0.0f, dMinY) * nearAnyWall;

	// Delicate animated capillary ripples on the free surface (not on flat glass contact)
	float freeSurfaceMask = (1.0f - wallMask) * smoothstep(0.15f, 0.65f, localNormal.y);
	float3 ripple = EvaluateCapillaryPerturb(localPos, time) * freeSurfaceMask;
	localNormal = normalize(wallNormal + ripple);
	worldNormal = normalize(mul(float4(localNormal, 0.0f), ContainerWorld).xyz);
	nView = normalize(mul(float4(worldNormal, 0.0f), View).xyz);

	float3 V = normalize(CameraEyeNear.xyz - worldPos);
	if (dot(worldNormal, V) < 0.0f)
	{
		worldNormal = -worldNormal;
		nView = -nView;
	}

	float2 thickFoam = FluidThickFoamTex.SampleLevel(LinearClampSampler, input.UV, 0);
	float splatThickness = max(thickFoam.x, 0.02f);

	// Snell-style screen-space refraction scaled by physical water depth with 2-step anti-bleed guard
	float rawSceneEyeZ = sceneNdcZ < 0.99999f ? LinearizeSceneDepth(sceneNdcZ) : (fluidEyeZ + splatThickness);
	float localWaterDepth = max(0.0f, rawSceneEyeZ - fluidEyeZ);
	float depthRefractScale = smoothstep(0.0f, 0.55f, localWaterDepth) * min(localWaterDepth * 0.42f + 0.28f, 1.30f);
	float refractAmt = RenderParams.x * depthRefractScale * (1.0f - wallMask * 0.72f);
	float2 refractOffset = float2(nView.x, -nView.y) * (refractAmt * 6.5f / max(fluidEyeZ, 1.0f));
	float maxOff = 0.024f;
	float offLen = length(refractOffset);
	if (offLen > maxOff)
	{
		refractOffset *= (maxOff / offLen);
	}
	float2 uvRefract = clamp(input.UV + refractOffset, invSize, 1.0f - invSize);

	float refSceneNdcZ = SceneDepthTex.SampleLevel(LinearClampSampler, uvRefract, 0);
	float refSceneEyeZ = refSceneNdcZ < 0.99999f ? LinearizeSceneDepth(refSceneNdcZ) : 1.0e5f;
	if (refSceneEyeZ < fluidEyeZ - 0.05f)
	{
		// Step halfway back before falling back to unrefracted UV to avoid hard seams around floating bodies
		float2 uvHalf = clamp(input.UV + refractOffset * 0.40f, invSize, 1.0f - invSize);
		float halfNdcZ = SceneDepthTex.SampleLevel(LinearClampSampler, uvHalf, 0);
		float halfEyeZ = halfNdcZ < 0.99999f ? LinearizeSceneDepth(halfNdcZ) : 1.0e5f;
		if (halfEyeZ >= fluidEyeZ - 0.05f)
		{
			uvRefract = uvHalf;
			refSceneNdcZ = halfNdcZ;
			refSceneEyeZ = halfEyeZ;
		}
		else
		{
			uvRefract = input.UV;
			refSceneNdcZ = sceneNdcZ;
			refSceneEyeZ = sceneNdcZ < 0.99999f ? LinearizeSceneDepth(sceneNdcZ) : 1.0e5f;
		}
	}

	// Clean refracted background sample
	float3 bgColor = SceneColorTex.SampleLevel(LinearClampSampler, uvRefract, 0).rgb;
	float geomWaterDepth = refSceneNdcZ < 0.99999f ? max(0.0f, refSceneEyeZ - fluidEyeZ) : splatThickness;

	// Beer-Lambert water absorption + scalar volumetric overhead in-scattering
	float opticalDepth = refSceneNdcZ < 0.99999f
		? lerp(splatThickness, min(splatThickness, geomWaterDepth + 0.12f), 0.82f)
		: splatThickness;
	float3 sigma = AbsorptionParams.xyz * AbsorptionParams.w;
	float3 transmittance = exp(-sigma * opticalDepth * 0.55f);

	float shadow = SampleShadowWorld(worldPos);
	float heightRatio = saturate((localPos.y - bmin.y) / max(bmax.y - bmin.y, 0.1f));
	float NdotL = saturate(dot(worldNormal, toLight));
	float volLight = lerp(0.58f, 1.32f, heightRatio) * (0.58f + 0.42f * shadow) * (0.76f + 0.34f * NdotL);
	float scatterWeight = 1.0f - exp(-opticalDepth * 0.58f);
	float3 shallowScatter = float3(0.20f, 0.39f, 0.55f);
	float3 deepScatter = float3(0.10f, 0.23f, 0.36f);
	float3 volumeScatter = lerp(shallowScatter, deepScatter, saturate(opticalDepth * 0.28f)) * volLight;
	float3 refractedColor = bgColor * transmittance + volumeScatter * scatterWeight;

	// Translucent wave-crest and forward subsurface scattering
	float thinness = exp(-opticalDepth * 0.38f);
	float wrapLight = pow(saturate(dot(worldNormal, toLight) * 0.5f + 0.5f), 1.6f);
	float backScatter = pow(saturate(dot(V, -toLight + worldNormal * 0.45f)), 3.0f);
	float crestFactor = (thinness * 0.72f + freeSurfaceMask * 0.38f) * (0.45f + 0.55f * shadow);
	refractedColor += float3(0.28f, 0.50f, 0.68f) * LightColorTime.xyz * ((wrapLight * 0.30f + backScatter * 0.42f) * crestFactor);

	// Physically-based Schlick Fresnel + high-contrast studio softbox reflection
	float NdotV = saturate(dot(worldNormal, V));
	float fresnel = 0.045f + 0.955f * pow(1.0f - NdotV, 3.6f);
	float3 R = reflect(-V, worldNormal);
	float3 envReflection = SampleStudioEnvironment(R);
	float reflWeight = saturate(fresnel * lerp(0.88f, 1.12f, freeSurfaceMask) + freeSurfaceMask * 0.11f);
	reflWeight = lerp(reflWeight, fresnel * 0.52f, wallMask * 0.65f);

	// GGX specular highlight
	float spec = GGXSpecular(worldNormal, V, toLight, lerp(0.042f, 0.095f, wallMask));
	float3 specularCol = LightColorTime.xyz * (spec * (0.45f + 0.55f * shadow) * 1.15f);

	// Crisp cool silver-blue edge meniscus and wave silhouette rim
	float3 meniscusGlow = float3(0.76f, 0.89f, 0.99f) * (meniscusMask * (0.38f + 0.42f * fresnel) + nearBottomEdge * 0.16f);
	float3 silhouetteRim = float3(0.44f, 0.66f, 0.84f) * (pow(1.0f - NdotV, 2.6f) * freeSurfaceMask * 0.24f);

	float3 waterCol = lerp(refractedColor, envReflection, reflWeight) + specularCol + meniscusGlow + silhouetteRim;

	// Soft filmic highlight rolloff
	waterCol = waterCol / (1.0f + waterCol * 0.18f);

	// Smooth alpha on razor-thin isolated edges to prevent aliasing
	float edgeAlpha = saturate(splatThickness * 14.0f + fresnel * 0.85f);
	return float4(saturate(waterCol), edgeAlpha);
}
