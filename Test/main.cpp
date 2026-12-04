
#include "stdio.h"
#include <string>
#include <vector>

#include "Test.h"

extern void TestCores();
extern void TestConstraintGraph();
extern void TestConstraintSolverRegression();
extern void TestFrictionPatches();
extern void TestJointDrives();
extern void TestFeatherstone();
extern void TestReducedRagdollQueries();
extern void TestClothModel();
extern void TestSurfaceCollision();
extern void TestSurfaceContact();
extern void TestTetrahedralMaterial();
extern void TestTetrahedralAsset();
extern void TestProjectiveDynamics();
extern void TestStressSolver();
extern void TestStrands();
extern void TestRigidAttachment();
extern void TestSparseJointSpaceDynamics();
extern void TestContactPersistence();
extern void TestContactOffsets();
extern void TestMeshContacts();
extern void TestCollisionFiltering();
extern void TestRuntimeDistanceField();
extern void TestDistanceFieldCollision();
extern void TestDistanceFieldMesh();
extern void TestDistanceFieldSweeps();
extern void TestFluidOptimization();
extern void TestAerodynamicsIncompressible();
extern void TestXPBDRigidSolver();
extern void TestVoxelMesh();
extern void TestPackedGEMM();
extern void TestMaths();
extern void TestCollision();
extern void TestCollisionPrimitive();
extern void TestGeometry();
extern void TestDestruction();
extern void TestSIMD();
extern void TestMatrix();
extern void TestOptimization();

static bool ShouldRun(const char* name, const std::vector<std::string>& filters)
{
	if (filters.empty())
	{
		return true;
	}
	for (const std::string& filter : filters)
	{
		if (filter == name || filter == "All")
		{
			return true;
		}
	}
	return false;
}

static void RunTestGroup(const char* name, void (*func)(), const std::vector<std::string>& filters)
{
	if (!ShouldRun(name, filters))
	{
		return;
	}

	printf("Running %s\n", name);
	func();
}

void TestAll(const std::vector<std::string>& filters)
{
	RunTestGroup("Core", TestCores, filters);
	RunTestGroup("ConstraintGraph", TestConstraintGraph, filters);
	RunTestGroup("ConstraintRegression", TestConstraintSolverRegression, filters);
	RunTestGroup("FrictionPatches", TestFrictionPatches, filters);
	RunTestGroup("JointDrives", TestJointDrives, filters);
	RunTestGroup("Featherstone", TestFeatherstone, filters);
	RunTestGroup("ReducedRagdollQueries", TestReducedRagdollQueries, filters);
	RunTestGroup("ClothModel", TestClothModel, filters);
	RunTestGroup("SurfaceCollision", TestSurfaceCollision, filters);
	RunTestGroup("SurfaceContact", TestSurfaceContact, filters);
	RunTestGroup("TetrahedralMaterial", TestTetrahedralMaterial, filters);
	RunTestGroup("TetrahedralAsset", TestTetrahedralAsset, filters);
	RunTestGroup("ProjectiveDynamics", TestProjectiveDynamics, filters);
	RunTestGroup("Stress", TestStressSolver, filters);
	RunTestGroup("Strands", TestStrands, filters);
	RunTestGroup("RigidAttachment", TestRigidAttachment, filters);
	RunTestGroup("SparseJointSpaceDynamics", TestSparseJointSpaceDynamics, filters);
	RunTestGroup("ContactPersistence", TestContactPersistence, filters);
	RunTestGroup("ContactOffsets", TestContactOffsets, filters);
	RunTestGroup("MeshContacts", TestMeshContacts, filters);
	RunTestGroup("CollisionFiltering", TestCollisionFiltering, filters);
	RunTestGroup("RuntimeDistanceField", TestRuntimeDistanceField, filters);
	RunTestGroup("DistanceFieldCollision", TestDistanceFieldCollision, filters);
	RunTestGroup("DistanceFieldMesh", TestDistanceFieldMesh, filters);
	RunTestGroup("DistanceFieldSweeps", TestDistanceFieldSweeps, filters);
	RunTestGroup("FluidOptimization", TestFluidOptimization, filters);
	RunTestGroup("AerodynamicsIncompressible", TestAerodynamicsIncompressible, filters);
	RunTestGroup("XPBD", TestXPBDRigidSolver, filters);
	RunTestGroup("VoxelMesh", TestVoxelMesh, filters);
	RunTestGroup("GEMM", TestPackedGEMM, filters);
	RunTestGroup("Maths", TestMaths, filters);
	RunTestGroup("Collision", TestCollision, filters);
	RunTestGroup("CollisionPrimitive", TestCollisionPrimitive, filters);
	RunTestGroup("Geometry", TestGeometry, filters);
	RunTestGroup("Destruction", TestDestruction, filters);
	RunTestGroup("SIMD", TestSIMD, filters);
	RunTestGroup("Matrix", TestMatrix, filters);
	RunTestGroup("Optimization", TestOptimization, filters);
}

int main(int argc, char** argv)
{
	setvbuf(stdout, nullptr, _IONBF, 0);
	TestResetFailures();

	std::vector<std::string> filters;
	for (int i = 1; i < argc; ++i)
	{
		filters.push_back(argv[i]);
	}

	printf("Running tests ...\n");
	TestAll(filters);

	const int failures = TestFailureCount();
	if (failures == 0)
	{
		printf("All Test Done\n");
		return 0;
	}

	printf("Tests FAILED: %d\n", failures);
	return 1;
}
