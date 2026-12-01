unit uUpperLimbModel;

interface

uses
  System.SysUtils,
  System.Classes,
  System.Math;

type
  TSimulationMode = (
    smSinusoidalSmooth,     // Smooth harmonic trajectory within [MinDeg, MaxDeg]
    smSinusoidalRectified,  // Rectified sinusoidal |Sin()| trajectory (Project1 / pend3dku reference)
    smPassiveDamped,        // Coupled double-pendulum forward dynamics (RK4-Nystrom) with joint damping
    smPassiveIdeal          // Conservative undamped double-pendulum forward dynamics (RK4-Nystrom)
  );

  TSegmentParams = record
    Length: Double;       // Segment length l (m)
    Mass: Double;         // Segment mass m (kg)
    COMDistance: Double;  // Center of mass distance c (m) from proximal joint
    InertiaCOM: Double;   // Moment of inertia I_com (kg*m^2) about COM
  end;

  TRangeOfMotion = record
    MinDeg: Double;       // Minimum joint angle (deg)
    MaxDeg: Double;       // Maximum joint angle (deg)
    FreqHz: Double;       // Motion cycle frequency f (Hz)
    PhaseRad: Double;     // Initial phase angle (rad)
  end;

  TUpperLimbROM = record
    ShoulderFlex: TRangeOfMotion;  // Sagittal flexion/extension (theta1)
    ShoulderAbd: TRangeOfMotion;   // Coronal abduction/adduction (phi1)
    ElbowFlex: TRangeOfMotion;     // Relative cubital flexion (theta_elbow)
    ForearmPron: TRangeOfMotion;   // Forearm axial pronation/supination (psi2)
    WristFlex: TRangeOfMotion;     // Radiocarpal flexion/extension (theta_w)
    FingerMCP: TRangeOfMotion;     // Metacarpophalangeal finger flexion
  end;

  TArmKinematicsState = record
    Time: Double;               // Simulation time t (s)

    // Shoulder kinematics (Sagittal plane theta1 and Coronal plane phi1)
    Theta1: Double;             // Shoulder sagittal angle from downward vertical (rad)
    Omega1: Double;             // Shoulder angular velocity (rad/s)
    Alpha1: Double;             // Shoulder angular acceleration (rad/s^2)
    Phi1: Double;               // Shoulder abduction angle from vertical coronal plane (rad)
    PhiOmega1: Double;          // Shoulder abduction angular velocity (rad/s)

    // Forearm and Elbow kinematics (relative cubital flexion theta2 - theta1)
    Theta2: Double;             // Forearm sagittal angle from downward vertical (rad)
    Omega2: Double;             // Forearm angular velocity (rad/s)
    Alpha2: Double;             // Forearm angular acceleration (rad/s^2)
    ElbowFlexion: Double;       // Relative elbow flexion angle (rad) = Theta2 - Theta1
    ElbowOmega: Double;         // Relative elbow angular velocity (rad/s) = Omega2 - Omega1
    ElbowAlpha: Double;         // Relative elbow angular acceleration (rad/s^2) = Alpha2 - Alpha1

    // Forearm pronation and distal hand / finger kinematics
    ForearmPronation: Double;   // Forearm pronation/supination angle (rad)
    WristFlexion: Double;       // Radiocarpal wrist flexion angle (rad)
    FingerMCP: Double;          // Metacarpophalangeal joint flexion (rad)
    FingerPIP: Double;          // Proximal interphalangeal joint flexion (rad)
    FingerDIP: Double;          // Distal interphalangeal joint flexion (rad)

    // Biomechanical coupled Lagrangian joint torques and system energetics
    TauShoulder: Double;        // Net coupled shoulder torque tau1 (N*m)
    TauElbow: Double;           // Net coupled elbow torque tau2 (N*m)
    TotalEnergy: Double;        // Mechanical energy Ek + Ep (J)

    // 3D Spatial coordinates of the distal hand tip / end-effector (m)
    HandTipX: Double;           // Anterior-Posterior / Sagittal coordinate
    HandTipY: Double;           // Superior-Inferior / Vertical coordinate
    HandTipZ: Double;           // Medial-Lateral / Coronal coordinate
  end;

  TUpperLimbModel = class
  private
    FBodyMassKg: Double;
    FBodyHeightCm: Double;

    // Segment anthropometric properties
    FUpperArm: TSegmentParams;
    FForearm: TSegmentParams;
    FHand: TSegmentParams;
    FCombinedForearmHand: TSegmentParams;

    // Joint Range of Motion (ROM) bounds & frequencies
    FROM: TUpperLimbROM;

    // Simulation configuration and state
    FMode: TSimulationMode;
    FDamping1: Double;          // Viscous damping coefficient at shoulder (N*m*s/rad)
    FDamping2: Double;          // Viscous damping coefficient at elbow (N*m*s/rad)
    FCurrentState: TArmKinematicsState;
    FHistory: TArray<TArmKinematicsState>;
    FHistoryCount: Integer;

    procedure ComputeAnthropometry;
    procedure AppendHistory(const AState: TArmKinematicsState);
    procedure ComputeKinematicDerivatives(
      const AROM: TRangeOfMotion;
      const ATime: Double;
      out APosRad, AVelRadSec, AAccRadSec2: Double
    );
  public
    const
      GRAVITY = 9.80665;        // Standard acceleration of gravity (m/s^2)

    constructor Create;
    destructor Destroy; override;

    procedure UpdateAnthropometry(const ABodyMassKg, AHeightCm: Double);
    procedure ResetSimulation;
    procedure Step(const ADt: Double);
    procedure StepRK4Nystrom(const ADt: Double);

    procedure ComputeEquationsOfMotion(
      const ATheta1, AOmega1, ATheta2, AOmega2: Double;
      out AAlpha1, AAlpha2, ATau1, ATau2: Double
    );

    procedure ComputeInverseDynamicsTorques(
      const ATheta1, AOmega1, AAlpha1,
            ATheta2, AOmega2, AAlpha2: Double;
      out ATau1, ATau2: Double
    );

    function ComputeTotalMechanicalEnergy(
      const ATheta1, AOmega1, ATheta2, AOmega2: Double
    ): Double;

    procedure ComputeEndEffector3D(
      const ATheta1, APhi1, ATheta2, AForearmPron, AWristFlex,
            AFingerMCP, AFingerPIP, AFingerDIP: Double;
      out AX, AY, AZ: Double
    ); overload;

    procedure ComputeEndEffector3D(
      const ATheta1, APhi1, ATheta2, AWristFlex: Double;
      out AX, AY, AZ: Double
    ); overload;

    function GetHistoryPoint(const AIndex: Integer): TArmKinematicsState;

    // Accessor properties
    property BodyMassKg: Double read FBodyMassKg write FBodyMassKg;
    property BodyHeightCm: Double read FBodyHeightCm write FBodyHeightCm;
    property ROM: TUpperLimbROM read FROM write FROM;
    property Mode: TSimulationMode read FMode write FMode;
    property Damping1: Double read FDamping1 write FDamping1;
    property Damping2: Double read FDamping2 write FDamping2;
    property UpperArm: TSegmentParams read FUpperArm;
    property Forearm: TSegmentParams read FForearm;
    property Hand: TSegmentParams read FHand;
    property CombinedForearmHand: TSegmentParams read FCombinedForearmHand;
    property CurrentState: TArmKinematicsState read FCurrentState;
    property HistoryCount: Integer read FHistoryCount;
  end;

implementation

{ TUpperLimbModel }

constructor TUpperLimbModel.Create;
begin
  inherited Create;
  FBodyMassKg := 70.0;
  FBodyHeightCm := 170.0;

  FDamping1 := 0.35; // Shoulder joint viscous damping (N*m*s/rad)
  FDamping2 := 0.18; // Elbow joint viscous damping (N*m*s/rad)

  FMode := smSinusoidalSmooth;
  FHistoryCount := 0;
  SetLength(FHistory, 0);

  // Default physiological Range of Motion (ROM) specifications
  // 1. Shoulder Sagittal Flexion/Extension: -25 deg (extension) to +85 deg (flexion), 0.50 Hz
  FROM.ShoulderFlex.MinDeg := -25.0;
  FROM.ShoulderFlex.MaxDeg := 85.0;
  FROM.ShoulderFlex.FreqHz := 0.50;
  FROM.ShoulderFlex.PhaseRad := 0.0;

  // 2. Shoulder Coronal Abduction/Adduction: 0 deg to 35 deg, 0.25 Hz
  FROM.ShoulderAbd.MinDeg := 0.0;
  FROM.ShoulderAbd.MaxDeg := 35.0;
  FROM.ShoulderAbd.FreqHz := 0.25;
  FROM.ShoulderAbd.PhaseRad := 0.0;

  // 3. Elbow Cubital Flexion/Extension: 10 deg to 125 deg, 0.75 Hz
  FROM.ElbowFlex.MinDeg := 10.0;
  FROM.ElbowFlex.MaxDeg := 125.0;
  FROM.ElbowFlex.FreqHz := 0.75;
  FROM.ElbowFlex.PhaseRad := 0.0;

  // 4. Forearm Pronation/Supination: -15 deg to +40 deg, 1.00 Hz
  FROM.ForearmPron.MinDeg := -15.0;
  FROM.ForearmPron.MaxDeg := 40.0;
  FROM.ForearmPron.FreqHz := 1.00;
  FROM.ForearmPron.PhaseRad := 0.0;

  // 5. Radiocarpal Wrist Flexion/Extension: -15 deg to +40 deg, 1.00 Hz
  FROM.WristFlex.MinDeg := -15.0;
  FROM.WristFlex.MaxDeg := 40.0;
  FROM.WristFlex.FreqHz := 1.00;
  FROM.WristFlex.PhaseRad := 0.0;

  // 6. Hand Metacarpophalangeal (MCP) Finger Flexion: 0 deg to 80 deg, 1.00 Hz
  FROM.FingerMCP.MinDeg := 0.0;
  FROM.FingerMCP.MaxDeg := 80.0;
  FROM.FingerMCP.FreqHz := 1.00;
  FROM.FingerMCP.PhaseRad := 0.0;

  ComputeAnthropometry;
  ResetSimulation;
end;

destructor TUpperLimbModel.Destroy;
begin
  SetLength(FHistory, 0);
  inherited Destroy;
end;

procedure TUpperLimbModel.UpdateAnthropometry(const ABodyMassKg, AHeightCm: Double);
begin
  FBodyMassKg := Max(1.0, ABodyMassKg);
  FBodyHeightCm := Max(40.0, AHeightCm);
  ComputeAnthropometry;
  ResetSimulation;
end;

procedure TUpperLimbModel.ComputeAnthropometry;
var
  H_m: Double;
  cComb, IComb: Double;
begin
  H_m := FBodyHeightCm * 0.01;

  // Standard Anthropometric scaling coefficients (Winter 2009 / Dempster 1955)
  // 1. Upper Arm (Brachium / Humerus)
  FUpperArm.Length := 0.186 * H_m;
  FUpperArm.Mass := 0.028 * FBodyMassKg;
  FUpperArm.COMDistance := 0.436 * FUpperArm.Length;
  FUpperArm.InertiaCOM := FUpperArm.Mass * Sqr(0.322 * FUpperArm.Length);

  // 2. Forearm (Antebrachium / Radius & Ulna)
  FForearm.Length := 0.146 * H_m;
  FForearm.Mass := 0.016 * FBodyMassKg;
  FForearm.COMDistance := 0.430 * FForearm.Length;
  FForearm.InertiaCOM := FForearm.Mass * Sqr(0.303 * FForearm.Length);

  // 3. Hand (Manus / Carpus, Metacarpus, Phalanges)
  FHand.Length := 0.108 * H_m;
  FHand.Mass := 0.006 * FBodyMassKg;
  FHand.COMDistance := 0.506 * FHand.Length;
  FHand.InertiaCOM := FHand.Mass * Sqr(0.297 * FHand.Length);

  // 4. Combined Forearm and Hand segment for coupled double-pendulum Lagrangian dynamics
  FCombinedForearmHand.Length := FForearm.Length + FHand.Length;
  FCombinedForearmHand.Mass := FForearm.Mass + FHand.Mass;

  // Center of mass distance from proximal elbow joint
  cComb := (FForearm.Mass * FForearm.COMDistance +
            FHand.Mass * (FForearm.Length + FHand.COMDistance)) /
           FCombinedForearmHand.Mass;
  FCombinedForearmHand.COMDistance := cComb;

  // Parallel axis theorem to combine forearm and hand inertias about combined COM
  IComb := FForearm.InertiaCOM + FForearm.Mass * Sqr(cComb - FForearm.COMDistance) +
           FHand.InertiaCOM + FHand.Mass * Sqr((FForearm.Length + FHand.COMDistance) - cComb);
  FCombinedForearmHand.InertiaCOM := IComb;
end;

procedure TUpperLimbModel.ComputeKinematicDerivatives(
  const AROM: TRangeOfMotion;
  const ATime: Double;
  out APosRad, AVelRadSec, AAccRadSec2: Double
);
var
  MinRad, MaxRad, MidRad, AmpRad: Double;
  DeltaRad, OmegaCyclic, PhaseTime: Double;
  SinVal, CosVal, SgnVal: Double;
begin
  MinRad := DegToRad(AROM.MinDeg);
  MaxRad := DegToRad(AROM.MaxDeg);
  MidRad := 0.5 * (MinRad + MaxRad);
  AmpRad := 0.5 * (MaxRad - MinRad);
  DeltaRad := MaxRad - MinRad;

  case FMode of
    smSinusoidalSmooth:
    begin
      // Smooth harmonic cosine trajectory: theta(t) = Mid - Amp * cos(2*pi*f*t + phi)
      // Smoothly oscillates between MinRad (at t=0) and MaxRad (at t=0.5/f) with zero initial velocity
      OmegaCyclic := 2.0 * Pi * AROM.FreqHz;
      PhaseTime := OmegaCyclic * ATime + AROM.PhaseRad;

      CosVal := Cos(PhaseTime);
      SinVal := Sin(PhaseTime);

      APosRad := MidRad - AmpRad * CosVal;
      AVelRadSec := AmpRad * OmegaCyclic * SinVal;
      AAccRadSec2 := AmpRad * Sqr(OmegaCyclic) * CosVal;
    end;

    smSinusoidalRectified:
    begin
      // Rectified absolute sinusoid matching Project1(1).exe / pend3dku(1).exe reference:
      // theta(t) = Min + (Max - Min) * |sin(pi*f*t + phi)|
      OmegaCyclic := Pi * AROM.FreqHz;
      PhaseTime := OmegaCyclic * ATime + AROM.PhaseRad;

      SinVal := Sin(PhaseTime);
      CosVal := Cos(PhaseTime);

      if SinVal >= 0.0 then
        SgnVal := 1.0
      else
        SgnVal := -1.0;

      APosRad := MinRad + DeltaRad * Abs(SinVal);
      AVelRadSec := DeltaRad * OmegaCyclic * CosVal * SgnVal;
      AAccRadSec2 := -DeltaRad * Sqr(OmegaCyclic) * Abs(SinVal);
    end;

  else
    // Passive or default static evaluation
    APosRad := MaxRad;
    AVelRadSec := 0.0;
    AAccRadSec2 := 0.0;
  end;
end;

type
  TMat3x3 = array[0..2, 0..2] of Double;
  TVec3 = array[0..2] of Double;

function MatMul(const A, B: TMat3x3): TMat3x3;
var
  r, c, k: Integer;
  Sum: Double;
begin
  for r := 0 to 2 do
    for c := 0 to 2 do
    begin
      Sum := 0.0;
      for k := 0 to 2 do
        Sum := Sum + A[r, k] * B[k, c];
      Result[r, c] := Sum;
    end;
end;

function MatVecMul(const M: TMat3x3; const V: TVec3): TVec3;
begin
  Result[0] := M[0, 0] * V[0] + M[0, 1] * V[1] + M[0, 2] * V[2];
  Result[1] := M[1, 0] * V[0] + M[1, 1] * V[1] + M[1, 2] * V[2];
  Result[2] := M[2, 0] * V[0] + M[2, 1] * V[1] + M[2, 2] * V[2];
end;

function MatRotX(const AngleRad: Double): TMat3x3;
var
  c, s: Double;
begin
  c := Cos(AngleRad);
  s := Sin(AngleRad);
  Result[0, 0] := 1.0; Result[0, 1] := 0.0; Result[0, 2] := 0.0;
  Result[1, 0] := 0.0; Result[1, 1] := c;   Result[1, 2] := -s;
  Result[2, 0] := 0.0; Result[2, 1] := s;   Result[2, 2] := c;
end;

function MatRotY(const AngleRad: Double): TMat3x3;
var
  c, s: Double;
begin
  c := Cos(AngleRad);
  s := Sin(AngleRad);
  Result[0, 0] := c;   Result[0, 1] := 0.0; Result[0, 2] := s;
  Result[1, 0] := 0.0; Result[1, 1] := 1.0; Result[1, 2] := 0.0;
  Result[2, 0] := -s;  Result[2, 1] := 0.0; Result[2, 2] := c;
end;

function MatRotZ(const AngleRad: Double): TMat3x3;
var
  c, s: Double;
begin
  c := Cos(AngleRad);
  s := Sin(AngleRad);
  Result[0, 0] := c;   Result[0, 1] := -s;  Result[0, 2] := 0.0;
  Result[1, 0] := s;   Result[1, 1] := c;   Result[1, 2] := 0.0;
  Result[2, 0] := 0.0; Result[2, 1] := 0.0; Result[2, 2] := 1.0;
end;

procedure TUpperLimbModel.ComputeEndEffector3D(
  const ATheta1, APhi1, ATheta2, AForearmPron, AWristFlex,
        AFingerMCP, AFingerPIP, AFingerDIP: Double;
  out AX, AY, AZ: Double
);
var
  L1, L2, Lh: Double;
  PalmLen, ProxLen, MidLen, DistLen: Double;
  ElbFlex: Double;
  M1, M2, Mw, Mmcp, Mpip, Mdip: TMat3x3;
  P_elbow, P_wrist, P_mcp, P_pip, P_dip, P_tip: TVec3;
  d1, d2, d_palm, d_prox, d_mid, d_dist: TVec3;
  v_down: TVec3;
begin
  L1 := FUpperArm.Length;
  L2 := FForearm.Length;
  Lh := FHand.Length;

  PalmLen := Lh * 0.44;
  ProxLen := Lh * 0.24;
  MidLen := Lh * 0.18;
  DistLen := Lh * 0.14;

  ElbFlex := ATheta2 - ATheta1;

  // 1. Glenohumeral orientation: Coronal Abduction Rx(Phi1), then Sagittal Flexion Rz(Theta1)
  M1 := MatMul(MatRotX(APhi1), MatRotZ(ATheta1));

  // Upper arm vector extending along local -Y
  v_down[0] := 0.0; v_down[1] := -L1; v_down[2] := 0.0;
  d1 := MatVecMul(M1, v_down);
  P_elbow := d1;

  // 2. Forearm orientation: Cubital Flexion Rz(ElbFlex), then Axial Pronation Ry(ForearmPron)
  M2 := MatMul(M1, MatMul(MatRotZ(ElbFlex), MatRotY(AForearmPron)));

  // Forearm vector extending along local -Y
  v_down[0] := 0.0; v_down[1] := -L2; v_down[2] := 0.0;
  d2 := MatVecMul(M2, v_down);
  P_wrist[0] := P_elbow[0] + d2[0];
  P_wrist[1] := P_elbow[1] + d2[1];
  P_wrist[2] := P_elbow[2] + d2[2];

  // 3. Wrist & Metacarpal Palm orientation: Radiocarpal Flexion Rz(WristFlex)
  Mw := MatMul(M2, MatRotZ(AWristFlex));

  // Palm vector extending along local -Y
  v_down[0] := 0.0; v_down[1] := -PalmLen; v_down[2] := 0.0;
  d_palm := MatVecMul(Mw, v_down);
  P_mcp[0] := P_wrist[0] + d_palm[0];
  P_mcp[1] := P_wrist[1] + d_palm[1];
  P_mcp[2] := P_wrist[2] + d_palm[2];

  // 4. Middle Finger Phalanx Kinematics (MCP -> PIP -> DIP -> Fingertip)
  Mmcp := MatMul(Mw, MatRotZ(AFingerMCP));
  v_down[0] := 0.0; v_down[1] := -ProxLen; v_down[2] := 0.0;
  d_prox := MatVecMul(Mmcp, v_down);
  P_pip[0] := P_mcp[0] + d_prox[0];
  P_pip[1] := P_mcp[1] + d_prox[1];
  P_pip[2] := P_mcp[2] + d_prox[2];

  Mpip := MatMul(Mmcp, MatRotZ(AFingerPIP));
  v_down[0] := 0.0; v_down[1] := -MidLen; v_down[2] := 0.0;
  d_mid := MatVecMul(Mpip, v_down);
  P_dip[0] := P_pip[0] + d_mid[0];
  P_dip[1] := P_pip[1] + d_mid[1];
  P_dip[2] := P_pip[2] + d_mid[2];

  Mdip := MatMul(Mpip, MatRotZ(AFingerDIP));
  v_down[0] := 0.0; v_down[1] := -DistLen; v_down[2] := 0.0;
  d_dist := MatVecMul(Mdip, v_down);
  P_tip[0] := P_dip[0] + d_dist[0];
  P_tip[1] := P_dip[1] + d_dist[1];
  P_tip[2] := P_dip[2] + d_dist[2];

  AX := P_tip[0];
  AY := P_tip[1];
  AZ := P_tip[2];
end;

procedure TUpperLimbModel.ComputeEndEffector3D(
  const ATheta1, APhi1, ATheta2, AWristFlex: Double;
  out AX, AY, AZ: Double
);
begin
  ComputeEndEffector3D(ATheta1, APhi1, ATheta2, 0.0, AWristFlex, 0.0, 0.0, 0.0, AX, AY, AZ);
end;

function TUpperLimbModel.ComputeTotalMechanicalEnergy(
  const ATheta1, AOmega1, ATheta2, AOmega2: Double
): Double;
var
  m1, m2, l1, c1, c2, I1, I2: Double;
  v1Sq, v2Sq, Ek, Ep, h1, h2: Double;
begin
  m1 := FUpperArm.Mass;
  m2 := FCombinedForearmHand.Mass;
  l1 := FUpperArm.Length;
  c1 := FUpperArm.COMDistance;
  c2 := FCombinedForearmHand.COMDistance;
  I1 := FUpperArm.InertiaCOM;
  I2 := FCombinedForearmHand.InertiaCOM;

  // Kinetic energy of proximal and distal links
  v1Sq := Sqr(c1 * AOmega1);
  v2Sq := Sqr(l1 * AOmega1) + Sqr(c2 * AOmega2) +
          2.0 * l1 * c2 * AOmega1 * AOmega2 * Cos(ATheta1 - ATheta2);

  Ek := 0.5 * m1 * v1Sq + 0.5 * I1 * Sqr(AOmega1) +
        0.5 * m2 * v2Sq + 0.5 * I2 * Sqr(AOmega2);

  // Gravitational potential energy referenced to lowest downward hanging position (y = 0 datum)
  h1 := c1 * (1.0 - Cos(ATheta1));
  h2 := l1 * (1.0 - Cos(ATheta1)) + c2 * (1.0 - Cos(ATheta2));
  Ep := m1 * GRAVITY * h1 + m2 * GRAVITY * h2;

  Result := Ek + Ep;
end;

procedure TUpperLimbModel.ComputeEquationsOfMotion(
  const ATheta1, AOmega1, ATheta2, AOmega2: Double;
  out AAlpha1, AAlpha2, ATau1, ATau2: Double
);
var
  m1, m2, l1, c1, c2, I1, I2: Double;
  M11, M12, M21, M22, Det: Double;
  Delta, SinD, CosD: Double;
  RHS1, RHS2: Double;
  RelOmega: Double;
begin
  m1 := FUpperArm.Mass;
  m2 := FCombinedForearmHand.Mass;
  l1 := FUpperArm.Length;
  c1 := FUpperArm.COMDistance;
  c2 := FCombinedForearmHand.COMDistance;
  I1 := FUpperArm.InertiaCOM;
  I2 := FCombinedForearmHand.InertiaCOM;

  Delta := ATheta1 - ATheta2;
  SinD := Sin(Delta);
  CosD := Cos(Delta);

  // Generalized inertia matrix components
  M11 := I1 + m1 * Sqr(c1) + m2 * Sqr(l1);
  M12 := m2 * l1 * c2 * CosD;
  M21 := M12;
  M22 := I2 + m2 * Sqr(c2);

  // Viscous joint damping in passive modes
  if FMode = smPassiveDamped then
  begin
    RelOmega := AOmega2 - AOmega1;
    ATau1 := -FDamping1 * AOmega1 + FDamping2 * RelOmega;
    ATau2 := -FDamping2 * RelOmega;
  end
  else
  begin
    ATau1 := 0.0;
    ATau2 := 0.0;
  end;

  // Right-hand side dynamic terms (damping + Coriolis/centrifugal + gravitational torque)
  RHS1 := ATau1 - m2 * l1 * c2 * SinD * Sqr(AOmega2) - (m1 * c1 + m2 * l1) * GRAVITY * Sin(ATheta1);
  RHS2 := ATau2 + m2 * l1 * c2 * SinD * Sqr(AOmega1) - m2 * c2 * GRAVITY * Sin(ATheta2);

  Det := M11 * M22 - M12 * M21;
  if Abs(Det) < 1e-12 then
  begin
    AAlpha1 := 0.0;
    AAlpha2 := 0.0;
  end
  else
  begin
    // Solve via Cramer's rule for coupled angular accelerations
    AAlpha1 := (RHS1 * M22 - RHS2 * M12) / Det;
    AAlpha2 := (M11 * RHS2 - M21 * RHS1) / Det;
  end;
end;

procedure TUpperLimbModel.ComputeInverseDynamicsTorques(
  const ATheta1, AOmega1, AAlpha1,
        ATheta2, AOmega2, AAlpha2: Double;
  out ATau1, ATau2: Double
);
var
  m1, m2, l1, c1, c2, I1, I2: Double;
  M11, M12, M21, M22: Double;
  Delta, SinD, CosD: Double;
begin
  m1 := FUpperArm.Mass;
  m2 := FCombinedForearmHand.Mass;
  l1 := FUpperArm.Length;
  c1 := FUpperArm.COMDistance;
  c2 := FCombinedForearmHand.COMDistance;
  I1 := FUpperArm.InertiaCOM;
  I2 := FCombinedForearmHand.InertiaCOM;

  Delta := ATheta1 - ATheta2;
  SinD := Sin(Delta);
  CosD := Cos(Delta);

  M11 := I1 + m1 * Sqr(c1) + m2 * Sqr(l1);
  M12 := m2 * l1 * c2 * CosD;
  M21 := M12;
  M22 := I2 + m2 * Sqr(c2);

  // Exact Lagrangian inverse dynamics:
  // Tau1 = M11 * Alpha1 + M12 * Alpha2 + m2*l1*c2*sin(Delta)*Omega2^2 + (m1*c1 + m2*l1)*g*sin(Theta1)
  // Tau2 = M21 * Alpha1 + M22 * Alpha2 - m2*l1*c2*sin(Delta)*Omega1^2 + m2*c2*g*sin(Theta2)
  ATau1 := M11 * AAlpha1 + M12 * AAlpha2 +
           m2 * l1 * c2 * SinD * Sqr(AOmega2) +
           (m1 * c1 + m2 * l1) * GRAVITY * Sin(ATheta1);

  ATau2 := M21 * AAlpha1 + M22 * AAlpha2 -
           m2 * l1 * c2 * SinD * Sqr(AOmega1) +
           m2 * c2 * GRAVITY * Sin(ATheta2);
end;

procedure TUpperLimbModel.ResetSimulation;
var
  InitTh1, InitW1, InitAl1: Double;
  InitTh2, InitW2, InitAl2: Double;
  InitElbTh, InitElbW, InitElbAl: Double;
  InitPhi, InitPhiW, InitPhiAl: Double;
  InitPron, InitPronW, InitPronAl: Double;
  InitWr, InitWrW, InitWrAl: Double;
  InitMcp, InitMcpW, InitMcpAl: Double;
  Tau1, Tau2: Double;
  TipX, TipY, TipZ: Double;
begin
  FCurrentState.Time := 0.0;

  if FMode in [smSinusoidalSmooth, smSinusoidalRectified] then
  begin
    // Evaluate exact analytical initial conditions at t = 0
    ComputeKinematicDerivatives(FROM.ShoulderFlex, 0.0, InitTh1, InitW1, InitAl1);
    ComputeKinematicDerivatives(FROM.ShoulderAbd, 0.0, InitPhi, InitPhiW, InitPhiAl);
    ComputeKinematicDerivatives(FROM.ElbowFlex, 0.0, InitElbTh, InitElbW, InitElbAl);
    ComputeKinematicDerivatives(FROM.ForearmPron, 0.0, InitPron, InitPronW, InitPronAl);
    ComputeKinematicDerivatives(FROM.WristFlex, 0.0, InitWr, InitWrW, InitWrAl);
    ComputeKinematicDerivatives(FROM.FingerMCP, 0.0, InitMcp, InitMcpW, InitMcpAl);

    InitTh2 := InitTh1 + InitElbTh;
    InitW2 := InitW1 + InitElbW;
    InitAl2 := InitAl1 + InitElbAl;

    ComputeInverseDynamicsTorques(InitTh1, InitW1, InitAl1, InitTh2, InitW2, InitAl2, Tau1, Tau2);
  end
  else
  begin
    // Passive double-pendulum mode: release arm from maximum ROM posture with zero initial velocity
    InitTh1 := DegToRad(FROM.ShoulderFlex.MaxDeg);
    InitW1 := 0.0;
    InitPhi := DegToRad(FROM.ShoulderAbd.MinDeg);
    InitPhiW := 0.0;

    InitElbTh := DegToRad(FROM.ElbowFlex.MaxDeg);
    InitElbW := 0.0;
    InitElbAl := 0.0;

    InitTh2 := InitTh1 + InitElbTh;
    InitW2 := 0.0;

    InitPron := DegToRad(FROM.ForearmPron.MinDeg);
    InitWr := DegToRad(FROM.WristFlex.MinDeg);
    InitMcp := DegToRad(FROM.FingerMCP.MinDeg);

    ComputeEquationsOfMotion(InitTh1, InitW1, InitTh2, InitW2, InitAl1, InitAl2, Tau1, Tau2);
  end;

  FCurrentState.Theta1 := InitTh1;
  FCurrentState.Omega1 := InitW1;
  FCurrentState.Alpha1 := InitAl1;
  FCurrentState.Phi1 := InitPhi;
  FCurrentState.PhiOmega1 := InitPhiW;

  FCurrentState.Theta2 := InitTh2;
  FCurrentState.Omega2 := InitW2;
  FCurrentState.Alpha2 := InitAl2;

  FCurrentState.ElbowFlexion := InitElbTh;
  FCurrentState.ElbowOmega := InitElbW;
  FCurrentState.ElbowAlpha := InitElbAl;

  FCurrentState.ForearmPronation := InitPron;
  FCurrentState.WristFlexion := InitWr;
  FCurrentState.FingerMCP := InitMcp;
  FCurrentState.FingerPIP := InitMcp * 1.10; // Biomechanically coupled PIP joint flexion
  FCurrentState.FingerDIP := InitMcp * 0.70; // Biomechanically coupled DIP joint flexion

  FCurrentState.TauShoulder := Tau1;
  FCurrentState.TauElbow := Tau2;
  FCurrentState.TotalEnergy := ComputeTotalMechanicalEnergy(InitTh1, InitW1, InitTh2, InitW2);

  ComputeEndEffector3D(
    InitTh1, InitPhi, InitTh2, InitPron, InitWr,
    InitMcp, InitMcp * 1.10, InitMcp * 0.70,
    TipX, TipY, TipZ
  );
  FCurrentState.HandTipX := TipX;
  FCurrentState.HandTipY := TipY;
  FCurrentState.HandTipZ := TipZ;

  FHistoryCount := 0;
  SetLength(FHistory, 1024);
  AppendHistory(FCurrentState);
end;

procedure TUpperLimbModel.AppendHistory(const AState: TArmKinematicsState);
begin
  if FHistoryCount >= Length(FHistory) then
    SetLength(FHistory, Length(FHistory) + 1024);

  FHistory[FHistoryCount] := AState;
  Inc(FHistoryCount);
end;

function TUpperLimbModel.GetHistoryPoint(const AIndex: Integer): TArmKinematicsState;
begin
  if (AIndex >= 0) and (AIndex < FHistoryCount) then
    Result := FHistory[AIndex]
  else
    Result := FCurrentState;
end;

procedure TUpperLimbModel.Step(const ADt: Double);
var
  NextTime: Double;
  Th1, W1, Al1: Double;
  Th2, W2, Al2: Double;
  ElbTh, ElbW, ElbAl: Double;
  Phi, PhiW, PhiAl: Double;
  Pron, PronW, PronAl: Double;
  Wr, WrW, WrAl: Double;
  Mcp, McpW, McpAl: Double;
  Tau1, Tau2: Double;
  TipX, TipY, TipZ: Double;
  DecayFactor: Double;
begin
  if FMode in [smPassiveDamped, smPassiveIdeal] then
  begin
    StepRK4Nystrom(ADt);

    // Gently relax distal joints in passive mode toward anatomical resting posture
    DecayFactor := Exp(-1.8 * ADt);
    FCurrentState.WristFlexion := FCurrentState.WristFlexion * DecayFactor;
    FCurrentState.FingerMCP := FCurrentState.FingerMCP * DecayFactor;
    FCurrentState.FingerPIP := FCurrentState.FingerMCP * 1.10;
    FCurrentState.FingerDIP := FCurrentState.FingerMCP * 0.70;

    ComputeEndEffector3D(
      FCurrentState.Theta1, FCurrentState.Phi1,
      FCurrentState.Theta2, FCurrentState.ForearmPronation, FCurrentState.WristFlexion,
      FCurrentState.FingerMCP, FCurrentState.FingerPIP, FCurrentState.FingerDIP,
      TipX, TipY, TipZ
    );
    FCurrentState.HandTipX := TipX;
    FCurrentState.HandTipY := TipY;
    FCurrentState.HandTipZ := TipZ;

    AppendHistory(FCurrentState);
    Exit;
  end;

  NextTime := FCurrentState.Time + ADt;

  // Analytical kinematic trajectory evaluation across all specified degrees of freedom
  ComputeKinematicDerivatives(FROM.ShoulderFlex, NextTime, Th1, W1, Al1);
  ComputeKinematicDerivatives(FROM.ShoulderAbd, NextTime, Phi, PhiW, PhiAl);
  ComputeKinematicDerivatives(FROM.ElbowFlex, NextTime, ElbTh, ElbW, ElbAl);
  ComputeKinematicDerivatives(FROM.ForearmPron, NextTime, Pron, PronW, PronAl);
  ComputeKinematicDerivatives(FROM.WristFlex, NextTime, Wr, WrW, WrAl);
  ComputeKinematicDerivatives(FROM.FingerMCP, NextTime, Mcp, McpW, McpAl);

  Th2 := Th1 + ElbTh;
  W2 := W1 + ElbW;
  Al2 := Al1 + ElbAl;

  // Compute exact inverse dynamics joint torques from coupled Lagrangian equations
  ComputeInverseDynamicsTorques(Th1, W1, Al1, Th2, W2, Al2, Tau1, Tau2);

  ComputeEndEffector3D(
    Th1, Phi, Th2, Pron, Wr,
    Mcp, Mcp * 1.10, Mcp * 0.70,
    TipX, TipY, TipZ
  );

  FCurrentState.Time := NextTime;
  FCurrentState.Theta1 := Th1;
  FCurrentState.Omega1 := W1;
  FCurrentState.Alpha1 := Al1;
  FCurrentState.Phi1 := Phi;
  FCurrentState.PhiOmega1 := PhiW;

  FCurrentState.Theta2 := Th2;
  FCurrentState.Omega2 := W2;
  FCurrentState.Alpha2 := Al2;

  FCurrentState.ElbowFlexion := ElbTh;
  FCurrentState.ElbowOmega := ElbW;
  FCurrentState.ElbowAlpha := ElbAl;

  FCurrentState.ForearmPronation := Pron;
  FCurrentState.WristFlexion := Wr;
  FCurrentState.FingerMCP := Mcp;
  FCurrentState.FingerPIP := Mcp * 1.10;
  FCurrentState.FingerDIP := Mcp * 0.70;

  FCurrentState.TauShoulder := Tau1;
  FCurrentState.TauElbow := Tau2;
  FCurrentState.TotalEnergy := ComputeTotalMechanicalEnergy(Th1, W1, Th2, W2);

  FCurrentState.HandTipX := TipX;
  FCurrentState.HandTipY := TipY;
  FCurrentState.HandTipZ := TipZ;

  AppendHistory(FCurrentState);
end;

procedure TUpperLimbModel.StepRK4Nystrom(const ADt: Double);
var
  SubStep, i: Integer;
  h: Double;
  y1, y2, dy1, dy2: Double;
  f1, f2, tau1, tau2: Double;
  k1_1, k1_2, k2_1, k2_2, k3_1, k3_2, k4_1, k4_2: Double;
  t1_mid, t2_mid, w1_mid, w2_mid: Double;
  TipX, TipY, TipZ: Double;
begin
  SubStep := 10;
  h := ADt / SubStep;

  y1 := FCurrentState.Theta1;
  dy1 := FCurrentState.Omega1;
  y2 := FCurrentState.Theta2;
  dy2 := FCurrentState.Omega2;

  for i := 1 to SubStep do
  begin
    // k1 = 0.5 * h * f(y, dy)
    ComputeEquationsOfMotion(y1, dy1, y2, dy2, f1, f2, tau1, tau2);
    k1_1 := 0.5 * h * f1;
    k1_2 := 0.5 * h * f2;

    // k2 = 0.5 * h * f(y + 0.5*h*(dy + 0.5*k1), dy + k1)
    t1_mid := y1 + 0.5 * h * (dy1 + 0.5 * k1_1);
    t2_mid := y2 + 0.5 * h * (dy2 + 0.5 * k1_2);
    w1_mid := dy1 + k1_1;
    w2_mid := dy2 + k1_2;
    ComputeEquationsOfMotion(t1_mid, w1_mid, t2_mid, w2_mid, f1, f2, tau1, tau2);
    k2_1 := 0.5 * h * f1;
    k2_2 := 0.5 * h * f2;

    // k3 = 0.5 * h * f(y + 0.5*h*(dy + 0.5*k1), dy + k2)
    w1_mid := dy1 + k2_1;
    w2_mid := dy2 + k2_2;
    ComputeEquationsOfMotion(t1_mid, w1_mid, t2_mid, w2_mid, f1, f2, tau1, tau2);
    k3_1 := 0.5 * h * f1;
    k3_2 := 0.5 * h * f2;

    // k4 = 0.5 * h * f(y + h*(dy + k3), dy + 2*k3)
    t1_mid := y1 + h * (dy1 + k3_1);
    t2_mid := y2 + h * (dy2 + k3_2);
    w1_mid := dy1 + 2.0 * k3_1;
    w2_mid := dy2 + 2.0 * k3_2;
    ComputeEquationsOfMotion(t1_mid, w1_mid, t2_mid, w2_mid, f1, f2, tau1, tau2);
    k4_1 := 0.5 * h * f1;
    k4_2 := 0.5 * h * f2;

    // State update: y = y + h*(dy + (k1+k2+k3)/3), dy = dy + (k1+2*k2+2*k3+k4)/3
    y1 := y1 + h * (dy1 + (k1_1 + k2_1 + k3_1) / 3.0);
    y2 := y2 + h * (dy2 + (k1_2 + k2_2 + k3_2) / 3.0);
    dy1 := dy1 + (k1_1 + 2.0 * k2_1 + 2.0 * k3_1 + k4_1) / 3.0;
    dy2 := dy2 + (k1_2 + 2.0 * k2_2 + 2.0 * k3_2 + k4_2) / 3.0;
  end;

  ComputeEquationsOfMotion(y1, dy1, y2, dy2, f1, f2, tau1, tau2);

  FCurrentState.Time := FCurrentState.Time + ADt;
  FCurrentState.Theta1 := y1;
  FCurrentState.Omega1 := dy1;
  FCurrentState.Alpha1 := f1;

  FCurrentState.Theta2 := y2;
  FCurrentState.Omega2 := dy2;
  FCurrentState.Alpha2 := f2;

  FCurrentState.ElbowFlexion := y2 - y1;
  FCurrentState.ElbowOmega := dy2 - dy1;
  FCurrentState.ElbowAlpha := f2 - f1;

  FCurrentState.TauShoulder := tau1;
  FCurrentState.TauElbow := tau2;
  FCurrentState.TotalEnergy := ComputeTotalMechanicalEnergy(y1, dy1, y2, dy2);

  ComputeEndEffector3D(
    FCurrentState.Theta1, FCurrentState.Phi1,
    FCurrentState.Theta2, FCurrentState.ForearmPronation, FCurrentState.WristFlexion,
    FCurrentState.FingerMCP, FCurrentState.FingerPIP, FCurrentState.FingerDIP,
    TipX, TipY, TipZ
  );
  FCurrentState.HandTipX := TipX;
  FCurrentState.HandTipY := TipY;
  FCurrentState.HandTipZ := TipZ;
end;

end.