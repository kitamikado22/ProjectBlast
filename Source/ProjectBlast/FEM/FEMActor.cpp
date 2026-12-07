// Fill out your copyright notice in the Description page of Project Settings.


#include "FEM/FEMActor.h"
#include "TetGenWrapper.h"
#include "KismetProceduralMeshLibrary.h"

static FFEMMatrix3 BuildCurrentMatrix(
	const FVector& A,
	const FVector& B,
	const FVector& C,
	const FVector& D)
{
	FFEMMatrix3 Ds;

	const FVector E1 = B - A;
	const FVector E2 = C - A;
	const FVector E3 = D - A;

	Ds.M[0][0] = E1.X;
	Ds.M[1][0] = E1.Y;
	Ds.M[2][0] = E1.Z;

	Ds.M[0][1] = E2.X;
	Ds.M[1][1] = E2.Y;
	Ds.M[2][1] = E2.Z;

	Ds.M[0][2] = E3.X;
	Ds.M[1][2] = E3.Y;
	Ds.M[2][2] = E3.Z;

	return Ds;
}

static FVector MultiplyStress(
	const FFEMMatrix3& S,
	const FVector& V)
{
	return FVector(
		S.M[0][0] * V.X + S.M[0][1] * V.Y + S.M[0][2] * V.Z,
		S.M[1][0] * V.X + S.M[1][1] * V.Y + S.M[1][2] * V.Z,
		S.M[2][0] * V.X + S.M[2][1] * V.Y + S.M[2][2] * V.Z
	);
}

static FFEMMatrix3 MatrixMultiply(
	const FFEMMatrix3& A,
	const FFEMMatrix3& B)
{
	FFEMMatrix3 R;

	for (int32 i = 0; i < 3; ++i)
	{
		for (int32 j = 0; j < 3; ++j)
		{
			for (int32 k = 0; k < 3; ++k)
			{
				R.M[i][j] += A.M[i][k] * B.M[k][j];
			}
		}
	}

	return R;
}

static FFEMMatrix3 MatrixTranspose(const FFEMMatrix3& A)
{
	FFEMMatrix3 R;

	for (int32 i = 0; i < 3; ++i)
	{
		for (int32 j = 0; j < 3; ++j)
		{
			R.M[i][j] = A.M[j][i];
		}
	}

	return R;
}

static float MatrixDeterminant(const FFEMMatrix3& A)
{
	return
		A.M[0][0] * (A.M[1][1] * A.M[2][2] - A.M[1][2] * A.M[2][1])
		- A.M[0][1] * (A.M[1][0] * A.M[2][2] - A.M[1][2] * A.M[2][0])
		+ A.M[0][2] * (A.M[1][0] * A.M[2][1] - A.M[1][1] * A.M[2][0]);
}

static bool MatrixInverse(
	const FFEMMatrix3& A,
	FFEMMatrix3& R)
{
	const float Det = MatrixDeterminant(A);

	if (FMath::Abs(Det) < 1.e-8f)
	{
		return false;
	}

	const float InvDet = 1.0f / Det;

	R.M[0][0] = (A.M[1][1] * A.M[2][2] - A.M[1][2] * A.M[2][1]) * InvDet;
	R.M[0][1] = (A.M[0][2] * A.M[2][1] - A.M[0][1] * A.M[2][2]) * InvDet;
	R.M[0][2] = (A.M[0][1] * A.M[1][2] - A.M[0][2] * A.M[1][1]) * InvDet;

	R.M[1][0] = (A.M[1][2] * A.M[2][0] - A.M[1][0] * A.M[2][2]) * InvDet;
	R.M[1][1] = (A.M[0][0] * A.M[2][2] - A.M[0][2] * A.M[2][0]) * InvDet;
	R.M[1][2] = (A.M[0][2] * A.M[1][0] - A.M[0][0] * A.M[1][2]) * InvDet;

	R.M[2][0] = (A.M[1][0] * A.M[2][1] - A.M[1][1] * A.M[2][0]) * InvDet;
	R.M[2][1] = (A.M[0][1] * A.M[2][0] - A.M[0][0] * A.M[2][1]) * InvDet;
	R.M[2][2] = (A.M[0][0] * A.M[1][1] - A.M[0][1] * A.M[1][0]) * InvDet;

	return true;
}


AFEMActor::AFEMActor()
{
	PrimaryActorTick.bCanEverTick = true;

	SourceMeshComponent = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("SourceMeshComponent"));
	RootComponent = SourceMeshComponent;

	ProceduralMeshComponent = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("ProceduralMeshComponent"));
	ProceduralMeshComponent->SetupAttachment(RootComponent);
	ProceduralMeshComponent->SetCollisionEnabled(ECollisionEnabled::NoCollision);
}

void AFEMActor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	TimeAccumulator += DeltaTime;

	const float FixedStep = SimulationStep;

	// 1フレームでの過剰な計算を防ぐ
	TimeAccumulator = FMath::Min(
		TimeAccumulator,
		FixedStep * 8.0f
	);

	while (TimeAccumulator >= FixedStep)
	{
		SimulateStep(FixedStep);

		TimeAccumulator -= FixedStep;
	}

	UpdateProceduralMesh();
}

void AFEMActor::SimulateStep(float DeltaTime)
{
	// 1. 力を初期化
	for (int32 i = 0; i < Forces.Num(); ++i)
	{
		Forces[i] = FVector::ZeroVector;
	}

	// 2. FEMによる内力を計算
	CalculateInternalForces();

	// 3. 時間積分
	Integrate(DeltaTime);
}

void AFEMActor::GenerateTetrahedralMesh()
{
	if (!SourceMeshComponent->GetStaticMesh()) return;

	// -------------------------------------------
	// StaticMeshから頂点とインデックスを取得
	// -------------------------------------------
	TArray<FVector> SourceVertices;
	TArray<int32> SourceIndices;
	const FStaticMeshLODResources& LOD = SourceMeshComponent->GetStaticMesh()->GetRenderData()->LODResources[0];

	const int32 VertexCount = LOD.VertexBuffers.PositionVertexBuffer.GetNumVertices();
	SourceVertices.SetNum(VertexCount);
	for (int32 i = 0; i < VertexCount; ++i)
	{
		SourceVertices[i] = FVector(LOD.VertexBuffers.PositionVertexBuffer.VertexPosition(i));
	}

	const int32 IndexCount = LOD.IndexBuffer.GetNumIndices();
	SourceIndices.SetNum(IndexCount);
	for (int32 i = 0; i < IndexCount; ++i)
	{
		SourceIndices[i] = LOD.IndexBuffer.GetIndex(i);
	}


	// -------------------------------------------
	// 重複したり、ほぼ同じ座標の頂点を削除してクリーンアップ
	// -------------------------------------------
	TArray<FVector> CleanVertices;
	TArray<int32> OldToNewIndexMap;
	OldToNewIndexMap.Init(-1, SourceVertices.Num());

	float WeldTolerance = 0.01f; // 統合する距離の閾値

	for (int32 i = 0; i < SourceVertices.Num(); ++i)
	{
		int32 FoundIndex = INDEX_NONE;
		for (int32 j = 0; j < CleanVertices.Num(); ++j)
		{
			if (FVector::DistSquared(SourceVertices[i], CleanVertices[j]) < FMath::Square(WeldTolerance))
			{
				FoundIndex = j;
				break;
			}
		}

		if (FoundIndex == INDEX_NONE)
		{
			FoundIndex = CleanVertices.Add(SourceVertices[i]);
		}

		OldToNewIndexMap[i] = FoundIndex;
	}

	// インデックスバッファの再構築
	TArray<int32> CleanIndices;
	for (int32 i = 0; i < SourceIndices.Num(); i += 3)
	{
		int32 V0 = OldToNewIndexMap[SourceIndices[i]];
		int32 V1 = OldToNewIndexMap[SourceIndices[i + 1]];
		int32 V2 = OldToNewIndexMap[SourceIndices[i + 2]];

		// 面積がゼロになってしまった（縮退した）三角形は除外する
		if (V0 != V1 && V1 != V2 && V2 != V0)
		{
			CleanIndices.Add(V0);
			CleanIndices.Add(V1);
			CleanIndices.Add(V2);
		}
	}


	// -------------------------------------------
	// TetGenの実行
	// -------------------------------------------
	tetgenio In, Out;

	In.numberofpoints = CleanVertices.Num();
	In.pointlist = new REAL[In.numberofpoints * 3];
	for (int32 i = 0; i < CleanVertices.Num(); i++)
	{
		In.pointlist[i * 3 + 0] = CleanVertices[i].X;
		In.pointlist[i * 3 + 1] = CleanVertices[i].Y;
		In.pointlist[i * 3 + 2] = CleanVertices[i].Z;
	}

	In.numberoffacets = CleanIndices.Num() / 3;
	In.facetlist = new tetgenio::facet[In.numberoffacets];
	In.facetmarkerlist = new int[In.numberoffacets];

	for (int32 f = 0; f < In.numberoffacets; f++)
	{
		tetgenio::facet& F = In.facetlist[f];
		F.numberofpolygons = 1;
		F.polygonlist = new tetgenio::polygon[1];
		F.polygonlist[0].numberofvertices = 3;
		F.polygonlist[0].vertexlist = new int[3];
		F.polygonlist[0].vertexlist[0] = CleanIndices[f * 3 + 0];
		F.polygonlist[0].vertexlist[1] = CleanIndices[f * 3 + 1];
		F.polygonlist[0].vertexlist[2] = CleanIndices[f * 3 + 2];
		F.numberofholes = 0;
		F.holelist = nullptr;
	}

	FString SwitchStr = FString::Printf(TEXT("pq1.5a%fnfMQ"), MaxTetrahedronVolume);
	// FString SwitchStr = TEXT("pnfMQ");
	char SwitchBuf[64];
	FCStringAnsi::Strncpy(SwitchBuf, TCHAR_TO_ANSI(*SwitchStr), 64);

	try
	{
		tetrahedralize(SwitchBuf, &In, &Out);
		UE_LOG(LogTemp, Log, TEXT("TetGen: %d points, %d tetrahedra generated."), Out.numberofpoints, Out.numberoftetrahedra);
	}
	catch (int error_code)
	{
		UE_LOG(LogTemp, Error, TEXT("TetGen failed: %d"), error_code);
		return;
	}
	

	// -------------------------------------------
	// TetGenの結果の保存
	// -------------------------------------------
	TetraVertices.Empty();
	TetraIndices.Empty();
	for (int32 i = 0; i < Out.numberofpoints; i++)
	{
		TetraVertices.Add(FVector(Out.pointlist[i * 3 + 0], Out.pointlist[i * 3 + 1], Out.pointlist[i * 3 + 2]));
	}
	for (int32 i = 0; i < Out.numberoftetrahedra; i++)
	{
		TetraIndices.Add(FIntVector4(
			Out.tetrahedronlist[i * 4 + 0], Out.tetrahedronlist[i * 4 + 1], 
			Out.tetrahedronlist[i * 4 + 2], Out.tetrahedronlist[i * 4 + 3]));
	}

	// -------------------------------------------
	// 四面体メッシュの描画
	// -------------------------------------------
	UpdateProceduralMesh();

	// 元のStaticMeshは非表示にする
	if (SourceMeshComponent)
	{
		SourceMeshComponent->SetVisibility(false);
	}

	// シミュレーション用データ初期化
	InitializeSimulation();
}

void AFEMActor::UpdateProceduralMesh()
{
	if (!ProceduralMeshComponent ||
		CurrentPositions.Num() == 0 ||
		TetraIndices.Num() == 0)
	{
		return;
	}

	TMap<FSortedFaceKey, FFaceData> FaceMap;

	for (const FIntVector4& Tet : TetraIndices)
	{
		// 四面体を構成する4つの面を定義
		int32 Faces[4][3] = {
			{ Tet.X, Tet.Y, Tet.Z },
			{ Tet.X, Tet.W, Tet.Y },
			{ Tet.Y, Tet.W, Tet.Z },
			{ Tet.Z, Tet.W, Tet.X }
		};

		for (int i = 0; i < 4; ++i)
		{
			FSortedFaceKey Key(Faces[i][0], Faces[i][1], Faces[i][2]);

			// マップに追加（既に存在すればその参照を取得）
			FFaceData& Data = FaceMap.FindOrAdd(Key);

			// 初めて追加された面なら、描画用の「元の頂点順序」を保存しておく
			if (Data.Count == 0)
			{
				Data.OriginalIndices[0] = Faces[i][0];
				Data.OriginalIndices[1] = Faces[i][1];
				Data.OriginalIndices[2] = Faces[i][2];
			}

			Data.Count++;
		}
	}

	// カウントが1の面（表面）だけを抽出してインデックスバッファを構築
	TArray<int32> RenderIndices;
	for (const auto& Pair : FaceMap)
	{
		if (Pair.Value.Count == 1)
		{
			RenderIndices.Add(Pair.Value.OriginalIndices[0]);
			RenderIndices.Add(Pair.Value.OriginalIndices[1]);
			RenderIndices.Add(Pair.Value.OriginalIndices[2]);
		}
	}

	TArray<FVector> Normals;
	TArray<FVector2D> UVs;
	TArray<FColor> VertexColors;
	TArray<FProcMeshTangent> Tangents;

	// 法線と接線を自動計算
	UKismetProceduralMeshLibrary::CalculateTangentsForMesh(TetraVertices, RenderIndices, UVs, Normals, Tangents);

	// PMCの更新
	ProceduralMeshComponent->CreateMeshSection(
		0,
		CurrentPositions,
		RenderIndices,
		Normals,
		UVs,
		VertexColors,
		Tangents,
		false
	);
}

void AFEMActor::InitializeSimulation()
{
	CurrentPositions = TetraVertices;

	Velocities.Init(FVector::ZeroVector, TetraVertices.Num());
	Forces.Init(FVector::ZeroVector, TetraVertices.Num());
	NodeMasses.Init(0.0f, TetraVertices.Num());

	// 四面体の体積を計算して質量を節点に分配
	for (const FIntVector4& Tet : TetraIndices)
	{
		const FVector& A = TetraVertices[Tet.X];
		const FVector& B = TetraVertices[Tet.Y];
		const FVector& C = TetraVertices[Tet.Z];
		const FVector& D = TetraVertices[Tet.W];

		// 体積：V = 1/6 * |(B - A)・((C - A)×(D - A))|
		const float Volume = FMath::Abs(
			FVector::DotProduct(
				B - A,
				FVector::CrossProduct(C - A, D - A)
			)
		) / 6.0f;

		// 質量：m = pV
		const float ElementMass = Density * Volume;

		const float NodeMass = ElementMass / 4.0f;

		NodeMasses[Tet.X] += NodeMass;
		NodeMasses[Tet.Y] += NodeMass;
		NodeMasses[Tet.Z] += NodeMass;
		NodeMasses[Tet.W] += NodeMass;
	}

	ElementData.Empty();

	for (const FIntVector4& Tet : TetraIndices)
	{
		const FVector& A = TetraVertices[Tet.X];
		const FVector& B = TetraVertices[Tet.Y];
		const FVector& C = TetraVertices[Tet.Z];
		const FVector& D = TetraVertices[Tet.W];

		FFEMMatrix3 Dm;

		const FVector E1 = B - A;
		const FVector E2 = C - A;
		const FVector E3 = D - A;

		// 列ベクトルとして格納
		Dm.M[0][0] = E1.X;
		Dm.M[1][0] = E1.Y;
		Dm.M[2][0] = E1.Z;

		Dm.M[0][1] = E2.X;
		Dm.M[1][1] = E2.Y;
		Dm.M[2][1] = E2.Z;

		Dm.M[0][2] = E3.X;
		Dm.M[1][2] = E3.Y;
		Dm.M[2][2] = E3.Z;

		FFEMElementData Data;

		Data.NodeIndices = Tet;

		const float Det = MatrixDeterminant(Dm);

		Data.Volume = FMath::Abs(Det) / 6.0f;

		if (!MatrixInverse(Dm, Data.InverseRestMatrix))
		{
			UE_LOG(LogTemp, Warning,
				TEXT("Invalid tetrahedron detected."));
			continue;
		}

		ElementData.Add(Data);
	}
}

void AFEMActor::CalculateInternalForces()
{
	const float E = YoungModulus;
	const float Nu = PoissonRatio;

	const float Mu = E / (2.0f * (1.0f + Nu));

	const float Lambda =
		E * Nu / ((1.0f + Nu) * (1.0f - 2.0f * Nu));

	for (const FFEMElementData& Element : ElementData)
	{
		const FIntVector4& Tet = Element.NodeIndices;

		const FVector& A = CurrentPositions[Tet.X];
		const FVector& B = CurrentPositions[Tet.Y];
		const FVector& C = CurrentPositions[Tet.Z];
		const FVector& D = CurrentPositions[Tet.W];

		// 現在形状行列
		const FFEMMatrix3 Ds =
			BuildCurrentMatrix(A, B, C, D);

		// 変形勾配 F = Ds * inverse(Dm)
		const FFEMMatrix3 F =
			MatrixMultiply(Ds, Element.InverseRestMatrix);

		// 微小ひずみ epsilon = 0.5(F + F^T) - I
		const FFEMMatrix3 Ft = MatrixTranspose(F);

		FFEMMatrix3 Strain;

		float Trace = 0.0f;

		for (int32 i = 0; i < 3; ++i)
		{
			for (int32 j = 0; j < 3; ++j)
			{
				Strain.M[i][j] =
					0.5f * (F.M[i][j] + Ft.M[i][j]);

				if (i == j)
				{
					Strain.M[i][j] -= 1.0f;
					Trace += Strain.M[i][j];
				}
			}
		}

		// 応力 sigma = lambda * tr(epsilon) * I + 2 * mu * epsilon
		FFEMMatrix3 Stress;

		for (int32 i = 0; i < 3; ++i)
		{
			for (int32 j = 0; j < 3; ++j)
			{
				Stress.M[i][j] =
					2.0f * Mu * Strain.M[i][j];

				if (i == j)
				{
					Stress.M[i][j] += Lambda * Trace;
				}
			}
		}

		// 形状関数の勾配
		// gradN1 = row 0 of inverse(Dm)^T
		const FFEMMatrix3& Inv = Element.InverseRestMatrix;

		const FVector GradN1(
			Inv.M[0][0], Inv.M[0][1], Inv.M[0][2]);

		const FVector GradN2(
			Inv.M[1][0], Inv.M[1][1], Inv.M[1][2]);

		const FVector GradN3(
			Inv.M[2][0], Inv.M[2][1], Inv.M[2][2]);

		const FVector GradN0 =
			-(GradN1 + GradN2 + GradN3);

		const FVector Gradients[4] =
		{
			GradN0, GradN1, GradN2, GradN3
		};

		const int32 NodeIds[4] =
		{
			Tet.X, Tet.Y, Tet.Z, Tet.W
		};

		// 各節点の内力を計算
		for (int32 i = 0; i < 4; ++i)
		{
			const FVector InternalForce =
				-Element.Volume *
				MultiplyStress(Stress, Gradients[i]);

			Forces[NodeIds[i]] += InternalForce;
		}
	}
}

void AFEMActor::Integrate(float DeltaTime)
{
	const FVector Gravity(0.0f, 0.0f, -980.0f);

	for (int32 i = 0; i < CurrentPositions.Num(); ++i)
	{
		const float Mass = NodeMasses[i];

		if (Mass <= KINDA_SMALL_NUMBER)
		{
			continue;
		}

		// 重力加速度
		const FVector Acceleration =
			Forces[i] / Mass + Gravity;

		// 速度更新
		Velocities[i] += Acceleration * DeltaTime;

		// 減衰
		Velocities[i] *=
			FMath::Exp(-Damping * DeltaTime);

		// 位置更新
		CurrentPositions[i] +=
			Velocities[i] * DeltaTime;
	}
}

void AFEMActor::ApplyContactForce(
	const FVector& ContactPoint,
	const FVector& ContactForce,
	float Radius)
{
	float WeightSum = 0.0f;

	TArray<float> Weights;
	Weights.SetNum(CurrentPositions.Num());

	// 節点ごとの重みを計算
	for (int32 i = 0; i < CurrentPositions.Num(); ++i)
	{
		const float DistanceSquared =
			FVector::DistSquared(
				CurrentPositions[i],
				ContactPoint);

		const float Weight = FMath::Exp(
			-DistanceSquared /
			(2.0f * Radius * Radius));

		Weights[i] = Weight;
		WeightSum += Weight;
	}

	if (WeightSum <= KINDA_SMALL_NUMBER)
	{
		return;
	}

	// 力を分配
	for (int32 i = 0; i < CurrentPositions.Num(); ++i)
	{
		Forces[i] +=
			ContactForce * (Weights[i] / WeightSum);
	}
}

void AFEMActor::CheckCollisionWith(AFEMActor* Other)
{
	if (!Other || Other == this)
	{
		return;
	}

	const FVector CenterA = GetActorLocation();
	const FVector CenterB = Other->GetActorLocation();

	const float RadiusA = CollisionRadius;
	const float RadiusB = Other->CollisionRadius;

	const FVector Difference = CenterB - CenterA;

	const float Distance = Difference.Size();

	const float Penetration =
		RadiusA + RadiusB - Distance;

	if (Penetration <= 0.0f)
	{
		return;
	}

	const FVector Normal =
		Difference.GetSafeNormal();

	// 接触点
	const FVector ContactPoint =
		CenterA + Normal * (RadiusA - Penetration * 0.5f);

	// 簡易的な接触剛性
	const float ContactStiffness = 5000.0f;

	const float ForceMagnitude =
		ContactStiffness * Penetration;

	const FVector ContactForce =
		Normal * ForceMagnitude;

	const FVector LocalPointA =
		GetActorTransform().InverseTransformPosition(ContactPoint);

	const FVector LocalForceA =
		GetActorTransform().InverseTransformVector(-ContactForce);

	const FVector LocalPointB =
		Other->GetActorTransform().InverseTransformPosition(ContactPoint);

	const FVector LocalForceB =
		Other->GetActorTransform().InverseTransformVector(ContactForce);

	ApplyContactForce(
		LocalPointA,
		LocalForceA,
		CollisionInfluenceRadius);

	Other->ApplyContactForce(
		LocalPointB,
		LocalForceB,
		CollisionInfluenceRadius);
}