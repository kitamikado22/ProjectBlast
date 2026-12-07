// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "ProceduralMeshComponent.h"
#include "FEMActor.generated.h"

// 3x3行列
struct FFEMMatrix3
{
    float M[3][3] = {};

    static FFEMMatrix3 Identity()
    {
        FFEMMatrix3 Result;

        Result.M[0][0] = 1.0f;
        Result.M[1][1] = 1.0f;
        Result.M[2][2] = 1.0f;

        return Result;
    }
};

struct FFEMElementData
{
    FFEMMatrix3 InverseRestMatrix;

    float Volume = 0.0f;

    FIntVector4 NodeIndices;
};

// 表面抽出用のハッシュキー構造体
struct FSortedFaceKey
{
    int32 V[3];

    FSortedFaceKey(int32 I0, int32 I1, int32 I2)
    {
        V[0] = I0; V[1] = I1; V[2] = I2;
        if (V[0] > V[1]) Swap(V[0], V[1]);
        if (V[1] > V[2]) Swap(V[1], V[2]);
        if (V[0] > V[1]) Swap(V[0], V[1]);
    }

    bool operator==(const FSortedFaceKey& Other) const
    {
        return V[0] == Other.V[0] && V[1] == Other.V[1] && V[2] == Other.V[2];
    }

    friend uint32 GetTypeHash(const FSortedFaceKey& Key)
    {
        return HashCombine(HashCombine(::GetTypeHash(Key.V[0]), ::GetTypeHash(Key.V[1])), ::GetTypeHash(Key.V[2]));
    }
};

// 面のデータ（元の頂点順序と出現回数を保持
struct FFaceData
{
    int32 OriginalIndices[3]; // 法線の向き（カリング）を維持するための元の順序
    int32 Count = 0;
};


/**
 * 有限要素法による物理シミュレーションを行うアクター
 */
UCLASS()
class PROJECTBLAST_API AFEMActor : public AActor
{
	GENERATED_BODY()
	
public:	
	AFEMActor();

    // 変換元のStaticMesh（ゲーム中は非表示にする）
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FEM")
    UStaticMeshComponent* SourceMeshComponent;

    // 描画用のProceduralMesh（四面体メッシュの表面を描画）
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "FEM")
    UProceduralMeshComponent* ProceduralMeshComponent;

    // TetGenに渡す体積パラメータ（数値を小さくするとメッシュが細かくなる）
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "FEM|TetGen")
    float MaxTetrahedronVolume = 10000.0f;

    // FEM用のシリアライズ（保存）されるデータ
    UPROPERTY(VisibleAnywhere, Category = "FEM|Data")
    TArray<FVector> TetraVertices;

    // 四面体のインデックス（1要素につき4つの頂点ID。便宜上 FIntVector4 を使用）
    UPROPERTY(VisibleAnywhere, Category = "FEM|Data")
    TArray<FIntVector4> TetraIndices;

    TArray<FFEMElementData> ElementData;


    // -------------------------------------------
    // FEMシミュレーション用のデータ
    // -------------------------------------------
    // 現在の変位する頂点の座標
    UPROPERTY(VisibleAnywhere, Category = "FEM|Simulation")
    TArray<FVector> CurrentPositions;

    // 頂点の速さ
    UPROPERTY(VisibleAnywhere, Category = "FEM|Simulation")
    TArray<FVector> Velocities;

    // 頂点に加わる力
    UPROPERTY(VisibleAnywhere, Category = "FEM|Simulation")
    TArray<FVector> Forces;

    // 頂点の質量
    UPROPERTY(VisibleAnywhere, Category = "FEM|Simulation")
    TArray<float> NodeMasses;

    // -------------------------------------------
    // FEM物理特性を決めるパラメータ
    // -------------------------------------------
    // ヤング率
    UPROPERTY(EditAnywhere, Category = "FEM|Physics")
    float YoungModulus = 1000.0f;

    // ポアソン比
    UPROPERTY(EditAnywhere, Category = "FEM|Physics")
    float PoissonRatio = 0.3f;

    // 密度
    UPROPERTY(EditAnywhere, Category = "FEM|Physics")
    float Density = 0.0024f;

    // 減衰
    UPROPERTY(EditAnywhere, Category = "FEM|Physics")
    float Damping = 2.0f;

    // シミュレーションの計算ステップ
    UPROPERTY(EditAnywhere, Category = "FEM|Physics")
    float SimulationStep = 1.0f / 60.0f;


    UPROPERTY(EditAnywhere, Category = "FEM|Collision")
    float CollisionRadius = 100.0f;

    UPROPERTY(EditAnywhere, Category = "FEM|Collision")
    float CollisionInfluenceRadius = 50.0f;


    float TimeAccumulator = 0.0f;


    virtual void Tick(float DeltaTime) override;

    void SimulateStep(float DeltaTime);

    // エディタのボタンから実行する変換関数
    UFUNCTION(CallInEditor, Category = "FEM|Action")
    void GenerateTetrahedralMesh();

	// 四面体メッシュの表面抽出と描画を行う関数
    void UpdateProceduralMesh();

    // シミュレーション用データ初期化
    void InitializeSimulation();

    void CalculateInternalForces();

    void Integrate(float DeltaTime);

    void ApplyContactForce(
        const FVector& ContactPoint,
        const FVector& ContactForce,
        float Radius);

    void CheckCollisionWith(AFEMActor* Other);

};
