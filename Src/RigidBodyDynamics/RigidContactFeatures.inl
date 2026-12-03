// Compiled as device functions by CUDA and embedded as shader source for DirectCompute and Metal.
RIGID_FUNCTION(
bool Nonzero(float3 v)
{
	return v.x != 0 || v.y != 0 || v.z != 0;
})
RIGID_FUNCTION(
float3 Rotate(float4 q, float3 v)
{
	float3 t = 2 * cross(float3(q.x,q.y,q.z), v);
	return v + q.w * t + cross(float3(q.x,q.y,q.z), t);
})
RIGID_FUNCTION(
float3 ToLocal(Shape box, float3 direction)
{
	return Rotate(float4(-box.q.x, -box.q.y, -box.q.z, box.q.w), direction);
})
RIGID_FUNCTION(
float3 Unit(float3 v, float3 fallback)
{
	float scale = max(abs(v.x), max(abs(v.y), abs(v.z)));
	if (scale > 0)
	{
		return normalize(float3(v.x / scale, v.y / scale, v.z / scale));
	}
	return fallback;
})
RIGID_FUNCTION(
float3 Axis(uint i)
{
	return float3(i == 0, i == 1, i == 2);
})
RIGID_FUNCTION(
uint Largest(float3 v)
{
	uint axis = v.y > v.x ? 1 : 0;
	return v.z > v[axis] ? 2 : axis;
})
// All kernels publish a normal from A towards B and signed surface distance.
RIGID_FUNCTION(
void Add(RIGID_REF(Patch) p, float3 a, float3 b, float3 normal, float limit, bool reverse)
{
	float distance = dot(b - a, normal);
	if (distance <= limit && p.count < 8)
	{
		p.normal = reverse ? -normal : normal;
		float3 worldA = (reverse ? b : a) + p.origin;
		StoreWitness(p, worldA, distance);
		++p.count;
	}
})
RIGID_FUNCTION(
void Face(Shape box, float3 direction, RIGID_OUT_ARRAY(float3, corners, 4))
{
	float3 local = ToLocal(box, direction);
	uint axis = Largest(abs(local)), u = (axis + 1) % 3, v = (axis + 2) % 3;
	bool positive = local[axis] >= 0;
	for (uint i = 0; i < 4; ++i)
	{
		float su = i == 2 || i == (positive ? 1 : 3) ? 1 : -1;
		float sv = i == 2 || i == (positive ? 3 : 1) ? 1 : -1;
		float3 corner = box.size * ((positive ? 1 : -1)*Axis(axis) + su*Axis(u) + sv*Axis(v));
		corners[i] = box.center + Rotate(box.q, corner);
	}
})
RIGID_FUNCTION(
void PlaneContact(Shape plane, Shape body, float limit, bool reverse, RIGID_REF(Patch) p)
{
	float3 points[4];
	uint n = 1;
	if (body.kind == Box)
	{
		Face(body, -plane.size, points);
		n = 4;
	}
	else
	{
		float3 support = body.center - plane.size * body.radius;
		float tilt = dot(body.size,plane.size);
		points[0] = tilt < 0 ? support + body.size : support - body.size;
		if (Nonzero(body.size) && abs(tilt) <= 1.0e-6f * length(body.size))
		{
			points[1] = tilt < 0 ? support - body.size : support + body.size;
			n = 2;
		}
	}
	for (uint i = 0; i < n; ++i)
	{
		float3 b = points[i];
		Add(p, b - plane.size * dot(b - plane.center, plane.size), b, plane.size, limit, reverse);
	}
})
// Closest points of two finite segments, including zero-length axes.
RIGID_FUNCTION(
void Segments(float3 a, float3 d, float3 b, float3 e, RIGID_OUT(float3) pa, RIGID_OUT(float3) pb)
{
	float3 offset = a - b;
	float aa = dot(d,d), ee = dot(e,e), de = dot(d,e);
	float da = dot(d,offset), eb = dot(e,offset);
	float s = aa > 0 ? saturate(-da / aa) : 0, t = 0;
	if (ee > 0)
	{
		float3 perpendicular = cross(d,e);
		float determinant = dot(perpendicular,perpendicular);
		if (determinant > 0)
		{
			s = saturate(dot(cross(e,offset),perpendicular) / determinant);
		}
		t = saturate((de * s + eb) / ee);
		if (aa > 0)
		{
			s = saturate((de * t - da) / aa);
		}
	}
	pa = a + s*d;
	pb = b + t*e;
})
RIGID_FUNCTION(
void RoundContact(Shape a, Shape b, float limit, RIGID_REF(Patch) p)
{
	float3 pa, pb;
	Segments(a.center-a.size, 2*a.size, b.center-b.size, 2*b.size, pa,pb);
	float3 normal = Unit(pb-pa, float3(0,0,0));
	if (!Nonzero(normal))
	{
		float3 axis = Unit(a.size, Unit(b.size, float3(0,0,0)));
		float3 perpendicular = cross(axis, abs(axis.x) < 0.8f ? float3(1,0,0) : float3(0,1,0));
		normal = Unit(cross(a.size,b.size), Unit(perpendicular, float3(1,0,0)));
	}
	float3 ua = Unit(a.size,float3(0,0,0)), ub = Unit(b.size,float3(0,0,0));
	float3 crossing = cross(ua,ub);
	if (Nonzero(ua) && Nonzero(ub) && dot(crossing,crossing) < 1.0e-12f)
	{
		float middle = dot(b.center-a.center,ua), span = abs(dot(b.size,ua));
		float lo = max(-length(a.size),middle-span), hi = min(length(a.size),middle+span);
		if (lo < hi)
		{
			for (uint i = 0; i < 2; ++i)
			{
				pa = a.center + ua*(i == 0 ? lo : hi);
				pb = b.center + ub*clamp(dot(pa-b.center,ub),-length(b.size),length(b.size));
				Add(p,pa + a.radius*normal,pb - b.radius*normal,normal,limit,false);
			}
			return;
		}
	}
	Add(p, pa + a.radius*normal, pb - b.radius*normal, normal, limit, false);
})
// An intersecting capsule axis lies inside the Minkowski sum of the box
// and the reflected segment. The nearest of its six possible facet normals
// gives the penetration direction before the spherical radius is added.
RIGID_FUNCTION(
void InteriorCapsule(Shape body, Shape box, float3 center, float3 segment, float limit, bool reverse, RIGID_REF(Patch) p)
{
	float depth = 3.402823e38f;
	uint selected = 0;
	float3 exitDirection = float3(0,0,0);
	for (uint i = 0; i < 6; ++i)
	{
		float3 axis = Axis(i%3);
		if (i >= 3)
		{
			axis = Unit(cross(segment,axis),float3(0,0,0));
			if (!Nonzero(axis))
			{
				continue;
			}
		}
		float distance = dot(abs(axis),box.size) + abs(dot(segment,axis)) - abs(dot(center,axis));
		if (distance < depth)
		{
			depth = distance;
			selected = i;
			exitDirection = dot(center,axis) < 0 ? -axis : axis;
		}
	}
	float3 axisPoint, boxPoint;
	if (selected < 3)
	{
		float tilt = dot(segment,exitDirection);
		float lo = -1, hi = 1;
		for (uint j = 0; j < 3; ++j)
		{
			if (j != selected && segment[j] != 0)
			{
				float t0 = (-box.size[j]-center[j])/segment[j];
				float t1 = ( box.size[j]-center[j])/segment[j];
				lo = max(lo,min(t0,t1));
				hi = min(hi,max(t0,t1));
			}
		}
		if (lo > hi)
		{
			p.count = 0xffffffff;
			return;
		}
		bool side = abs(tilt) <= 1.0e-6f*length(segment);
		float first = tilt < 0 ? 1 : -1;
		if (!side && (first < lo-1.0e-5f || first > hi+1.0e-5f))
		{
			p.count = 0xffffffff;
			return;
		}
		for (uint k = 0; k < (side && hi > lo ? 2u : 1u); ++k)
		{
			axisPoint = center + segment * (side ? (k == 0 ? lo : hi) : first);
			boxPoint = axisPoint + exitDirection*(box.size[selected]-dot(axisPoint,exitDirection));
			Add(p,box.center+Rotate(box.q,axisPoint-exitDirection*body.radius),box.center+Rotate(box.q,boxPoint),
				-Rotate(box.q,exitDirection),limit,reverse);
		}
	}
	else
	{
		uint edge = selected-3;
		float3 corner = box.size*float3(exitDirection.x >= 0 ? 1 : -1,exitDirection.y >= 0 ? 1 : -1,exitDirection.z >= 0 ? 1 : -1);
		corner += Axis(edge)*(-box.size[edge]-corner[edge]);
		Segments(center-segment,2*segment,corner,2*box.size[edge]*Axis(edge),axisPoint,boxPoint);
		Add(p,box.center+Rotate(box.q,axisPoint-exitDirection*body.radius),box.center+Rotate(box.q,boxPoint),
			-Rotate(box.q,exitDirection),limit,reverse);
	}
})
// Distance to an AABB is piecewise quadratic along the capsule axis. Split
// at slab crossings and minimize over each interval with fixed active faces.
RIGID_FUNCTION(
void RoundBox(Shape body, Shape box, float limit, bool reverse, RIGID_REF(Patch) p)
{
	float3 center = ToLocal(box, body.center-box.center);
	float3 segment = ToLocal(box, body.size);
	float3 onAxis = center, onBox = clamp(center,-box.size,box.size);
	if (Nonzero(segment))
	{
		float3 a = center-segment, d = 2*segment;
		float cuts[8];
		cuts[0] = 0; cuts[1] = 1;
		uint count = 2;
		for (uint axis = 0; axis < 3; ++axis)
		{
			if (d[axis] != 0)
			{
				for (int side = -1; side <= 1; side += 2)
				{
					float cut = (side*box.size[axis]-a[axis])/d[axis];
					if (cut > 0 && cut < 1)
					{
						uint j = count++;
						while (j > 0)
						{
							if (cuts[j-1] <= cut)
							{
								break;
							}
							cuts[j] = cuts[j-1];
							--j;
						}
						cuts[j] = cut;
					}
				}
			}
		}
		float best = dot(onAxis-onBox,onAxis-onBox);
		for (uint i = 1; i < count; ++i)
		{
			float mid = 0.5f*(cuts[i-1]+cuts[i]);
			float3 x = a+d*mid;
			float3 diff = x-clamp(x,-box.size,box.size);
			float3 slope = float3(diff.x != 0, diff.y != 0, diff.z != 0)*d;
			float rate = dot(slope,slope);
			float t = rate > 0 ? clamp(mid-dot(diff,slope)/rate,cuts[i-1],cuts[i]) : mid;
			x = a+d*t;
			float3 projected = clamp(x,-box.size,box.size);
			float squared = dot(projected-x,projected-x);
			if (squared < best)
			{
				best = squared; onAxis = x; onBox = projected;
			}
		}
	}
	float3 delta = onBox-onAxis;
	if (!Nonzero(delta))
	{
		if (Nonzero(segment))
		{
			InteriorCapsule(body,box,center,segment,limit,reverse,p);
			return;
		}
		float3 slack = box.size-abs(center);
		uint axis = Largest(-slack);
		float sign = center[axis] < 0 ? -1 : 1;
		onBox += Axis(axis) * (sign * box.size[axis] - onBox[axis]);
		delta = -sign * Axis(axis);
	}
	float3 normal = Unit(Rotate(box.q,Unit(delta,float3(1,0,0))),float3(1,0,0));
	Add(p, box.center+Rotate(box.q,onAxis)+body.radius*normal, box.center+Rotate(box.q,onBox),
		normal,limit,reverse);
})

RIGID_FUNCTION(
float BoxRadius(Shape b,float3 axis)
{
	return dot(b.size,abs(ToLocal(b,axis)));
})
RIGID_FUNCTION(
bool TestAxis(Shape a, Shape b, float3 axis, uint feature, float limit,
	RIGID_REF(float) best, RIGID_REF(uint) selected, RIGID_REF(float3) normal)
{
	float projection = dot(b.center-a.center,axis);
	float separation = abs(projection) - (BoxRadius(a,axis) + BoxRadius(b,axis));
	if (separation > limit)
	{
		return false;
	}
	float tie = feature >= 6 && selected < 6 ? 8.0e-7f * (BoxRadius(a,axis) + BoxRadius(b,axis)) : 0;
	if (separation > best + tie)
	{
		best = separation; selected = feature; normal = projection < 0 ? -axis : axis;
	}
	return true;
})
RIGID_FUNCTION(
void Clip(RIGID_REF_ARRAY(float3, polygon, 8), RIGID_REF(uint) count, uint axis, float side, float extent)
{
	float3 result[8];
	uint n = 0;
	if (count == 0)
	{
		return;
	}
	float3 previous = polygon[count-1];
	float last = side*previous[axis]-extent;
	for (uint i = 0; i < count; ++i)
	{
		float3 current = polygon[i];
		float next = side*current[axis]-extent;
		if ((last < 0 && next > 0) || (last > 0 && next < 0))
		{
			result[n++] = previous + (current-previous)*(last/(last-next));
		}
		if (next <= 0)
		{
			result[n++] = current;
		}
		previous = current; last = next;
	}
	count = n;
	for (uint j = 0; j < n; ++j)
	{
		polygon[j] = result[j];
	}
})
RIGID_FUNCTION(
float3 EdgeStart(Shape box,uint axis,float3 facing)
{
	float3 direction = ToLocal(box,facing);
	float3 corner = float3(direction.x >= 0 ? 1 : -1,direction.y >= 0 ? 1 : -1,direction.z >= 0 ? 1 : -1)*box.size;
	corner += Axis(axis) * (-box.size[axis] - corner[axis]);
	return box.center+Rotate(box.q,corner);
})
RIGID_FUNCTION(
void BoxContact(Shape a, Shape b, float limit, RIGID_REF(Patch) p)
{
	float3 axesA[3], axesB[3];
	float best = -3.402823e38f;
	float3 normal = float3(0,0,0);
	uint selected = 0;
	for (uint i = 0; i < 3; ++i)
	{
		float3 axis = Axis(i);
		axesA[i] = Rotate(a.q,axis);
		axesB[i] = Rotate(b.q,axis);
		if (!TestAxis(a,b,axesA[i],i,limit,best,selected,normal) ||
			!TestAxis(a,b,axesB[i],3+i,limit,best,selected,normal))
		{
			return;
		}
	}
	for (uint u = 0; u < 3; ++u)
	{
		for (uint v = 0; v < 3; ++v)
		{
			float3 axis = cross(axesA[u],axesB[v]);
			float length2 = dot(axis,axis);
			if (length2 > 1.0e-12f && !TestAxis(a,b,axis/sqrt(length2),6+3*u+v,limit,best,selected,normal))
			{
				return;
			}
		}
	}
	if (selected >= 6)
	{
		uint u = (selected-6)/3, v = (selected-6)%3;
		float3 pa,pb;
		Segments(EdgeStart(a,u,normal),2*a.size[u]*axesA[u],EdgeStart(b,v,-normal),2*b.size[v]*axesB[v],pa,pb);
		float3 delta = pb-pa;
		// Outside overlapping edge spans the true separation is a vertex distance.
		if (best > 0)
		{
			normal = Unit(delta,normal);
		}
		Add(p,pa,pb,normal,limit,false);
		return;
	}
	bool flip = selected >= 3;
	Shape ref = a, incident = b;
	float3 faceNormal = normal;
	if (flip)
	{
		ref = b; incident = a; faceNormal = -normal;
	}
	uint faceAxis = selected % 3, sideU = (faceAxis+1)%3, sideV = (faceAxis+2)%3;
	float3 corners[4], polygon[8];
	Face(incident,-faceNormal,corners);
	for (uint j = 0; j < 4; ++j)
	{
		polygon[j] = ToLocal(ref,corners[j]-ref.center);
	}
	uint count = 4;
	Clip(polygon,count,sideU,1,ref.size[sideU]);
	Clip(polygon,count,sideU,-1,ref.size[sideU]);
	Clip(polygon,count,sideV,1,ref.size[sideV]);
	Clip(polygon,count,sideV,-1,ref.size[sideV]);
	for (uint k = 0; k < count; ++k)
	{
		float3 bPoint = ref.center+Rotate(ref.q,polygon[k]);
		float gap = dot(bPoint-ref.center,faceNormal)-ref.size[faceAxis];
		Add(p,bPoint-gap*faceNormal,bPoint,faceNormal,limit,flip);
	}
	if (p.count == 0)
	{
		p.count = 0xffffffff;
	}
})

RIGID_FUNCTION(
void FindContacts(Shape a, Shape b, float limit, RIGID_REF(Patch) p)
{
	p.origin = a.center;
	b.center -= p.origin;
	a.center = float3(0, 0, 0);
	if (a.kind == Plane || b.kind == Plane)
	{
		if (a.kind == Plane && b.kind != Plane)
		{
			PlaneContact(a,b,limit,false,p);
		}
		else if (b.kind == Plane && a.kind != Plane)
		{
			PlaneContact(b,a,limit,true,p);
		}
	}
	else if (a.kind == Round && b.kind == Round)
	{
		RoundContact(a,b,limit,p);
	}
	else if (a.kind == Box && b.kind == Box)
	{
		BoxContact(a,b,limit,p);
	}
	else if (a.kind == Box)
	{
		RoundBox(b,a,limit,true,p);
	}
	else
	{
		RoundBox(a,b,limit,false,p);
	}
})
