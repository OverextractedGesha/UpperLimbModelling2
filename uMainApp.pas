unit uMainApp;

interface

uses
  Winapi.Windows, Winapi.Messages, Winapi.OpenGL,
  System.SysUtils, System.Classes, System.Math,
  Vcl.Graphics, Vcl.Controls, Vcl.Forms, Vcl.Dialogs,
  Vcl.StdCtrls, Vcl.ExtCtrls, Vcl.Samples.Spin,
  VclTee.TeEngine, VclTee.Series, VclTee.TeeProcs, VclTee.Chart, VclTee.TeCanvas,
  uUpperLimbModel;

type
  TVisualTheme = (vtNaturalSkin, vtMusculoskeletal, vtBionicRobot);

  TPoint3D = record
    X, Y, Z: Double;
  end;

  TForm1 = class(TForm)
    procedure FormCreate(Sender: TObject);
    procedure FormDestroy(Sender: TObject);
    procedure FormResize(Sender: TObject);
    procedure FormMouseWheel(Sender: TObject; Shift: TShiftState;
      WheelDelta: Integer; MousePos: TPoint; var Handled: Boolean);
  private
    // Core Biomechanical Double-Pendulum Model & State
    FModel: TUpperLimbModel;
    FIsRunning: Boolean;
    FIsReplaying: Boolean;
    FReplayIndex: Integer;
    FFormatSettings: TFormatSettings;

    // 3D End-Effector Trajectory Ribbon
    FTrail: array of TPoint3D;
    FTrailCount: Integer;

    // OpenGL Hardware Rendering Context & Quadric
    FMyDC: HDC;
    FMyRC: HGLRC;
    FMyPalette: HPALETTE;
    FQuadric: GLUquadricObj;

    // Mouse Interaction for 3D Viewport Orbiting
    FIsMouseDragging: Boolean;
    FPrevMouseX: Integer;
    FPrevMouseY: Integer;

    // Visual Palette & Material Styling
    FCurrentTheme: TVisualTheme;

    // UI Panels Layout
    FPnlLeft: TPanel;
    FScrollLeft: TScrollBox;
    FPnlCenter: TPanel;
    FPnlRight: TPanel;
    FPnlViewport: TPanel;
    FPnlBottomAnthro: TPanel;

    // Left Panel Group 1: Body Anthropometrics
    FGrpBody: TGroupBox;
    FLblMass: TLabel;
    FLblHeight: TLabel;
    FEdtMass: TEdit;
    FEdtHeight: TEdit;

    // Left Panel Group 2: Trajectory & Range of Motion (ROM)
    FGrpROM: TGroupBox;
    FLblMode: TLabel;
    FCmbMode: TComboBox;

    FLblShldFlex: TLabel;
    FEdtShldMin: TEdit;
    FEdtShldMax: TEdit;
    FEdtShldFreq: TEdit;

    FLblShldAbd: TLabel;
    FEdtAbdMax: TEdit;
    FEdtAbdFreq: TEdit;

    FLblElbowFlex: TLabel;
    FEdtElbMin: TEdit;
    FEdtElbMax: TEdit;
    FEdtElbFreq: TEdit;

    FLblDistalROM: TLabel;
    FEdtWristMax: TEdit;
    FEdtFingerMax: TEdit;
    FEdtDistalFreq: TEdit;

    FBtnStart: TButton;
    FBtnReplay: TButton;

    // Left Panel Group 3: Camera & Visual Appearance
    FGrpVisuals: TGroupBox;
    FLblCamPreset: TLabel;
    FCmbCamPreset: TComboBox;
    FLblTheme: TLabel;
    FCmbTheme: TComboBox;

    FLblPitch: TLabel;
    FSpnPitch: TSpinEdit;
    FLblYaw: TLabel;
    FSpnYaw: TSpinEdit;
    FLblRoll: TLabel;
    FSpnRoll: TSpinEdit;
    FLblZoom: TLabel;
    FSpnZoom: TSpinEdit;

    FChkShowTrail: TCheckBox;
    FChkShowEnvironment: TCheckBox;

    // Left Panel Group 4: Live Motion Readings
    FGrpReadings: TGroupBox;
    FLblReadings: TLabel;

    // Left Panel Action Buttons
    FBtnSave: TButton;
    FBtnClose: TButton;

    // Center Panel: Segment Anthropometry Summary
    FGrpAnthro: TGroupBox;
    FMemoAnthro: TMemo;

    // Right Panel: 3 Stacked Real-Time TeeCharts
    FChartShoulder: TChart;
    FSeriesShoulderFlex: TLineSeries;
    FSeriesShoulderAbd: TLineSeries;
    FSeriesElbowFlex: TLineSeries;

    FChartDistal: TChart;
    FSeriesWristFlex: TLineSeries;
    FSeriesFingerMCP: TLineSeries;
    FSeriesFingerPIP: TLineSeries;

    FChartTorque: TChart;
    FSeriesTorqueShld: TLineSeries;
    FSeriesTorqueElbw: TLineSeries;

    // Simulation Clock
    FTimerSim: TTimer;

    // Subroutine Initializations & Setup
    procedure BuildUserInterface;
    procedure ConfigureCharts;
    procedure UpdateResponsiveLayout;
    procedure SetupPixelFormat;
    procedure InitOpenGL;
    procedure GetPhysicalViewportSize(out AWidth, AHeight: Integer);
    procedure ResizeOpenGLViewport;

    // OpenGL 3D Render Pipeline Components
    procedure RenderOpenGLScene;
    procedure SetThemeMaterial(const APart: string);
    procedure DrawFloorGrid;
    procedure DrawAxesTriad;
    procedure DrawThoraxAnchor;
    procedure DrawShoulderJoint(const ARadius: Double);
    procedure DrawUpperArmSegment(const ALength, ARadProx, ARadDist: Double);
    procedure DrawElbowJoint(const ARadius: Double);
    procedure DrawForearmSegment(const ALength, ARadProx, ARadDist: Double);
    procedure DrawWristJoint(const ARadius: Double);
    procedure DrawMetacarpalPalm(const ALength, AWidth, AThickness: Double);
    procedure DrawArticulatedHand(
      const AHandLen, AWristFlexDeg, AFingerMCPDeg, AFingerPIPDeg, AFingerDIPDeg: Double
    );
    procedure DrawUpperLimb3D(const AState: TArmKinematicsState);
    procedure DrawTrajectoryTrail;

    // Trajectory Ribbon Storage Management
    procedure AppendTrajectoryPoint(const AX, AY, AZ: Double);
    procedure ClearTrajectoryTrail;

    // Display Updaters
    procedure UpdateAnthropometryDisplay;
    procedure UpdateReadingsDisplay(const AState: TArmKinematicsState);
    procedure ClearAllCharts;
    procedure AppendChartPoint(const AState: TArmKinematicsState);
    procedure ApplyROMFromInputs;

    // UI Event Handlers
    procedure OnParamChange(Sender: TObject);
    procedure OnModeChange(Sender: TObject);
    procedure OnCamPresetChange(Sender: TObject);
    procedure OnThemeChange(Sender: TObject);
    procedure OnCameraSpinChange(Sender: TObject);
    procedure OnStartClick(Sender: TObject);
    procedure OnReplayClick(Sender: TObject);
    procedure OnSaveDataClick(Sender: TObject);
    procedure OnCloseClick(Sender: TObject);
    procedure OnTimerTick(Sender: TObject);
    procedure OnViewportResize(Sender: TObject);
    procedure OnViewportMouseDown(Sender: TObject; Button: TMouseButton; Shift: TShiftState; X, Y: Integer);
    procedure OnViewportMouseMove(Sender: TObject; Shift: TShiftState; X, Y: Integer);
    procedure OnViewportMouseUp(Sender: TObject; Button: TMouseButton; Shift: TShiftState; X, Y: Integer);
  public
  end;

var
  Form1: TForm1;

implementation

{$R *.dfm}

// Lighting and Material Constants
const
  mat_specular: array[0..3] of GLfloat = (0.65, 0.65, 0.70, 1.0);
  mat_shininess: GLfloat = 45.0;
  light_position: array[0..3] of GLfloat = (1.5, 2.0, 2.5, 1.0);
  light_ambient: array[0..3] of GLfloat = (0.35, 0.38, 0.42, 1.0);
  light_diffuse: array[0..3] of GLfloat = (0.90, 0.92, 0.95, 1.0);

{ TForm1 }

procedure TForm1.FormCreate(Sender: TObject);
begin
  Scaled := False;
  FFormatSettings := TFormatSettings.Create;
  FFormatSettings.DecimalSeparator := '.';

  Caption := '3D Upper Limb Biomechanical Modeling & Kinematic Trajectory (Assignment 2)';
  WindowState := wsMaximized;
  ClientWidth := 1366;
  ClientHeight := 768;
  Position := poScreenCenter;
  Color := RGB(244, 246, 249);

  Font.Name := 'Segoe UI';
  Font.Height := -13;

  FModel := TUpperLimbModel.Create;
  FIsRunning := False;
  FIsReplaying := False;
  FReplayIndex := 0;
  FCurrentTheme := vtNaturalSkin;

  FTrailCount := 0;
  SetLength(FTrail, 512);

  BuildUserInterface;
  ConfigureCharts;
  UpdateResponsiveLayout;
  InitOpenGL;

  OnParamChange(nil);
  UpdateReadingsDisplay(FModel.CurrentState);
  RenderOpenGLScene;
end;

procedure TForm1.FormDestroy(Sender: TObject);
begin
  if Assigned(FTimerSim) then
  begin
    FTimerSim.Enabled := False;
    FTimerSim.OnTimer := nil;
  end;

  if FQuadric <> nil then
  begin
    gluDeleteQuadric(FQuadric);
    FQuadric := nil;
  end;

  if FMyRC <> 0 then
  begin
    wglMakeCurrent(0, 0);
    wglDeleteContext(FMyRC);
    FMyRC := 0;
  end;

  if (FMyDC <> 0) and Assigned(FPnlViewport) then
  begin
    ReleaseDC(FPnlViewport.Handle, FMyDC);
    FMyDC := 0;
  end;

  if FMyPalette <> 0 then
  begin
    DeleteObject(FMyPalette);
    FMyPalette := 0;
  end;

  SetLength(FTrail, 0);
  FreeAndNil(FModel);
end;

procedure TForm1.BuildUserInterface;
begin
  // 1. Left Control Panel
  FPnlLeft := TPanel.Create(Self);
  FPnlLeft.Parent := Self;
  FPnlLeft.BevelOuter := bvNone;
  FPnlLeft.Color := clWhite;

  FScrollLeft := TScrollBox.Create(Self);
  FScrollLeft.Parent := FPnlLeft;
  FScrollLeft.Align := alClient;
  FScrollLeft.BorderStyle := bsNone;
  FScrollLeft.Color := clWhite;

  // GroupBox 1: Body Measurements
  FGrpBody := TGroupBox.Create(Self);
  FGrpBody.Parent := FScrollLeft;
  FGrpBody.Caption := 'Anthropometric Scaling (Winter/Dempster)';

  FLblMass := TLabel.Create(Self);
  FLblMass.Parent := FGrpBody;
  FLblMass.Caption := 'Mass (kg):';

  FEdtMass := TEdit.Create(Self);
  FEdtMass.Parent := FGrpBody;
  FEdtMass.Text := '70.0';
  FEdtMass.OnChange := OnParamChange;

  FLblHeight := TLabel.Create(Self);
  FLblHeight.Parent := FGrpBody;
  FLblHeight.Caption := 'Height (cm):';

  FEdtHeight := TEdit.Create(Self);
  FEdtHeight.Parent := FGrpBody;
  FEdtHeight.Text := '170.0';
  FEdtHeight.OnChange := OnParamChange;

  // GroupBox 2: Trajectory & Range of Motion (ROM)
  FGrpROM := TGroupBox.Create(Self);
  FGrpROM.Parent := FScrollLeft;
  FGrpROM.Caption := 'Range of Motion (ROM) & Trajectory Mode';

  FLblMode := TLabel.Create(Self);
  FLblMode.Parent := FGrpROM;
  FLblMode.Caption := 'Simulation Mode:';

  FCmbMode := TComboBox.Create(Self);
  FCmbMode.Parent := FGrpROM;
  FCmbMode.Style := csDropDownList;
  FCmbMode.Items.Add('1. Sinusoidal Harmonic (Smooth)');
  FCmbMode.Items.Add('2. Sinusoidal Rectified (|Sin| Ref)');
  FCmbMode.Items.Add('3. Passive Damped Pendulum (RK4)');
  FCmbMode.Items.Add('4. Passive Ideal Pendulum (RK4)');
  FCmbMode.ItemIndex := 0;
  FCmbMode.OnChange := OnModeChange;

  FLblShldFlex := TLabel.Create(Self);
  FLblShldFlex.Parent := FGrpROM;
  FLblShldFlex.Caption := 'Shld Flex [Min, Max, Freq]:';

  FEdtShldMin := TEdit.Create(Self);
  FEdtShldMin.Parent := FGrpROM;
  FEdtShldMin.Text := '-25.0';
  FEdtShldMin.OnChange := OnParamChange;

  FEdtShldMax := TEdit.Create(Self);
  FEdtShldMax.Parent := FGrpROM;
  FEdtShldMax.Text := '85.0';
  FEdtShldMax.OnChange := OnParamChange;

  FEdtShldFreq := TEdit.Create(Self);
  FEdtShldFreq.Parent := FGrpROM;
  FEdtShldFreq.Text := '0.50';
  FEdtShldFreq.OnChange := OnParamChange;

  FLblShldAbd := TLabel.Create(Self);
  FLblShldAbd.Parent := FGrpROM;
  FLblShldAbd.Caption := 'Shld Abd [Max, Freq]:';

  FEdtAbdMax := TEdit.Create(Self);
  FEdtAbdMax.Parent := FGrpROM;
  FEdtAbdMax.Text := '35.0';
  FEdtAbdMax.OnChange := OnParamChange;

  FEdtAbdFreq := TEdit.Create(Self);
  FEdtAbdFreq.Parent := FGrpROM;
  FEdtAbdFreq.Text := '0.25';
  FEdtAbdFreq.OnChange := OnParamChange;

  FLblElbowFlex := TLabel.Create(Self);
  FLblElbowFlex.Parent := FGrpROM;
  FLblElbowFlex.Caption := 'Elbow Flex [Min, Max, Freq]:';

  FEdtElbMin := TEdit.Create(Self);
  FEdtElbMin.Parent := FGrpROM;
  FEdtElbMin.Text := '10.0';
  FEdtElbMin.OnChange := OnParamChange;

  FEdtElbMax := TEdit.Create(Self);
  FEdtElbMax.Parent := FGrpROM;
  FEdtElbMax.Text := '125.0';
  FEdtElbMax.OnChange := OnParamChange;

  FEdtElbFreq := TEdit.Create(Self);
  FEdtElbFreq.Parent := FGrpROM;
  FEdtElbFreq.Text := '0.75';
  FEdtElbFreq.OnChange := OnParamChange;

  FLblDistalROM := TLabel.Create(Self);
  FLblDistalROM.Parent := FGrpROM;
  FLblDistalROM.Caption := 'Wrist Max, Finger Max, Freq:';

  FEdtWristMax := TEdit.Create(Self);
  FEdtWristMax.Parent := FGrpROM;
  FEdtWristMax.Text := '40.0';
  FEdtWristMax.OnChange := OnParamChange;

  FEdtFingerMax := TEdit.Create(Self);
  FEdtFingerMax.Parent := FGrpROM;
  FEdtFingerMax.Text := '80.0';
  FEdtFingerMax.OnChange := OnParamChange;

  FEdtDistalFreq := TEdit.Create(Self);
  FEdtDistalFreq.Parent := FGrpROM;
  FEdtDistalFreq.Text := '1.00';
  FEdtDistalFreq.OnChange := OnParamChange;

  FBtnStart := TButton.Create(Self);
  FBtnStart.Parent := FGrpROM;
  FBtnStart.Caption := 'Start';
  FBtnStart.Font.Style := [fsBold];
  FBtnStart.OnClick := OnStartClick;

  FBtnReplay := TButton.Create(Self);
  FBtnReplay.Parent := FGrpROM;
  FBtnReplay.Caption := 'Replay';
  FBtnReplay.OnClick := OnReplayClick;

  // GroupBox 3: Camera & Visual Appearance
  FGrpVisuals := TGroupBox.Create(Self);
  FGrpVisuals.Parent := FScrollLeft;
  FGrpVisuals.Caption := 'Camera View & 3D Visual Theme';

  FLblCamPreset := TLabel.Create(Self);
  FLblCamPreset.Parent := FGrpVisuals;
  FLblCamPreset.Caption := 'Camera Preset:';

  FCmbCamPreset := TComboBox.Create(Self);
  FCmbCamPreset.Parent := FGrpVisuals;
  FCmbCamPreset.Style := csDropDownList;
  FCmbCamPreset.Items.Add('Full Upper Limb 3D');
  FCmbCamPreset.Items.Add('Hand Robot Closeup');
  FCmbCamPreset.Items.Add('Sagittal Plane (Lateral)');
  FCmbCamPreset.Items.Add('Coronal Plane (Anterior)');
  FCmbCamPreset.ItemIndex := 0;
  FCmbCamPreset.OnChange := OnCamPresetChange;

  FLblTheme := TLabel.Create(Self);
  FLblTheme.Parent := FGrpVisuals;
  FLblTheme.Caption := 'Visual Theme:';

  FCmbTheme := TComboBox.Create(Self);
  FCmbTheme.Parent := FGrpVisuals;
  FCmbTheme.Style := csDropDownList;
  FCmbTheme.Items.Add('Natural Anatomical Skin');
  FCmbTheme.Items.Add('Musculoskeletal (Bone/Muscle)');
  FCmbTheme.Items.Add('Bionic Hand Robot');
  FCmbTheme.ItemIndex := 0;
  FCmbTheme.OnChange := OnThemeChange;

  FLblPitch := TLabel.Create(Self);
  FLblPitch.Parent := FGrpVisuals;
  FLblPitch.Caption := 'Pitch:';

  FSpnPitch := TSpinEdit.Create(Self);
  FSpnPitch.Parent := FGrpVisuals;
  FSpnPitch.MinValue := -89;
  FSpnPitch.MaxValue := 89;
  FSpnPitch.Value := 15;
  FSpnPitch.OnChange := OnCameraSpinChange;

  FLblYaw := TLabel.Create(Self);
  FLblYaw.Parent := FGrpVisuals;
  FLblYaw.Caption := 'Yaw:';

  FSpnYaw := TSpinEdit.Create(Self);
  FSpnYaw.Parent := FGrpVisuals;
  FSpnYaw.MinValue := -180;
  FSpnYaw.MaxValue := 180;
  FSpnYaw.Value := -35;
  FSpnYaw.OnChange := OnCameraSpinChange;

  FLblRoll := TLabel.Create(Self);
  FLblRoll.Parent := FGrpVisuals;
  FLblRoll.Caption := 'Roll:';

  FSpnRoll := TSpinEdit.Create(Self);
  FSpnRoll.Parent := FGrpVisuals;
  FSpnRoll.MinValue := -180;
  FSpnRoll.MaxValue := 180;
  FSpnRoll.Value := 0;
  FSpnRoll.OnChange := OnCameraSpinChange;

  FLblZoom := TLabel.Create(Self);
  FLblZoom.Parent := FGrpVisuals;
  FLblZoom.Caption := 'Zoom (%):';

  FSpnZoom := TSpinEdit.Create(Self);
  FSpnZoom.Parent := FGrpVisuals;
  FSpnZoom.MinValue := 40;
  FSpnZoom.MaxValue := 400;
  FSpnZoom.Value := 100;
  FSpnZoom.OnChange := OnCameraSpinChange;

  FChkShowTrail := TCheckBox.Create(Self);
  FChkShowTrail.Parent := FGrpVisuals;
  FChkShowTrail.Caption := 'Show 3D Trajectory Ribbon';
  FChkShowTrail.Checked := True;
  FChkShowTrail.OnClick := OnCameraSpinChange;

  FChkShowEnvironment := TCheckBox.Create(Self);
  FChkShowEnvironment.Parent := FGrpVisuals;
  FChkShowEnvironment.Caption := 'Show 3D Axes & Floor Grid';
  FChkShowEnvironment.Checked := True;
  FChkShowEnvironment.OnClick := OnCameraSpinChange;

  // GroupBox 4: Real-time Motion Readings
  FGrpReadings := TGroupBox.Create(Self);
  FGrpReadings.Parent := FScrollLeft;
  FGrpReadings.Caption := 'Kinematic & Dynamic Readings';

  FLblReadings := TLabel.Create(Self);
  FLblReadings.Parent := FGrpReadings;
  FLblReadings.AutoSize := False;
  FLblReadings.Font.Name := 'Consolas';
  FLblReadings.Font.Height := -12;

  // Action Buttons
  FBtnSave := TButton.Create(Self);
  FBtnSave.Parent := FScrollLeft;
  FBtnSave.Caption := 'Save CSV Data';
  FBtnSave.OnClick := OnSaveDataClick;

  FBtnClose := TButton.Create(Self);
  FBtnClose.Parent := FScrollLeft;
  FBtnClose.Caption := 'Close';
  FBtnClose.OnClick := OnCloseClick;

  // 2. Center Panel (OpenGL Viewport + Anthropometry Memo)
  FPnlCenter := TPanel.Create(Self);
  FPnlCenter.Parent := Self;
  FPnlCenter.BevelOuter := bvNone;
  FPnlCenter.Color := clWhite;

  FPnlViewport := TPanel.Create(Self);
  FPnlViewport.Parent := FPnlCenter;
  FPnlViewport.BevelOuter := bvNone;
  FPnlViewport.FullRepaint := False;
  FPnlViewport.OnResize := OnViewportResize;
  FPnlViewport.OnMouseDown := OnViewportMouseDown;
  FPnlViewport.OnMouseMove := OnViewportMouseMove;
  FPnlViewport.OnMouseUp := OnViewportMouseUp;

  FPnlBottomAnthro := TPanel.Create(Self);
  FPnlBottomAnthro.Parent := FPnlCenter;
  FPnlBottomAnthro.BevelOuter := bvNone;
  FPnlBottomAnthro.Color := clWhite;

  FGrpAnthro := TGroupBox.Create(Self);
  FGrpAnthro.Parent := FPnlBottomAnthro;
  FGrpAnthro.Caption := 'Segment Anthropometry & Motion Bounds Summary';

  FMemoAnthro := TMemo.Create(Self);
  FMemoAnthro.Parent := FGrpAnthro;
  FMemoAnthro.BorderStyle := bsNone;
  FMemoAnthro.ReadOnly := True;
  FMemoAnthro.ScrollBars := ssBoth;
  FMemoAnthro.Font.Name := 'Consolas';
  FMemoAnthro.Font.Height := -12;
  FMemoAnthro.Color := clWhite;

  // 3. Right Panel (3 Stacked Charts)
  FPnlRight := TPanel.Create(Self);
  FPnlRight.Parent := Self;
  FPnlRight.BevelOuter := bvNone;
  FPnlRight.Color := clWhite;

  FChartShoulder := TChart.Create(Self);
  FChartShoulder.Parent := FPnlRight;

  FChartDistal := TChart.Create(Self);
  FChartDistal.Parent := FPnlRight;

  FChartTorque := TChart.Create(Self);
  FChartTorque.Parent := FPnlRight;

  // 4. Simulation Clock
  FTimerSim := TTimer.Create(Self);
  FTimerSim.Interval := 20; // 50 Hz simulation updates (dt = 0.02 s)
  FTimerSim.Enabled := False;
  FTimerSim.OnTimer := OnTimerTick;
end;

procedure TForm1.UpdateResponsiveLayout;
var
  TotalW, TotalH: Integer;
  LeftW, RightW, CenterW, Gap: Integer;
  ColW, HalfW, ThirdW: Integer;
  AnthroH, ChartH1, ChartH2, ChartH3: Integer;
begin
  if not Assigned(FTimerSim) then
    Exit;

  TotalW := Max(1024, ClientWidth);
  TotalH := Max(680, ClientHeight);
  Gap := 8;

  LeftW := Max(310, Round(TotalW * 0.24));
  RightW := Max(380, Round(TotalW * 0.32));
  CenterW := TotalW - LeftW - RightW - (Gap * 2);

  FPnlLeft.SetBounds(0, 0, LeftW, TotalH);
  FPnlCenter.SetBounds(LeftW + Gap, 0, CenterW, TotalH);
  FPnlRight.SetBounds(LeftW + Gap + CenterW + Gap, 0, RightW, TotalH);

  ColW := LeftW - 24;
  HalfW := (ColW - 16) div 2;
  ThirdW := (ColW - 20) div 3;

  // Left Panel internal component bounds inside ScrollBox
  FGrpBody.SetBounds(8, 8, ColW, 82);
  FLblMass.SetBounds(12, 22, HalfW, 16);
  FLblHeight.SetBounds(18 + HalfW, 22, HalfW, 16);
  FEdtMass.SetBounds(12, 42, HalfW, 26);
  FEdtHeight.SetBounds(18 + HalfW, 42, HalfW, 26);

  FGrpROM.SetBounds(8, 96, ColW, 304);
  FLblMode.SetBounds(12, 20, ColW - 24, 16);
  FCmbMode.SetBounds(12, 38, ColW - 24, 26);

  FLblShldFlex.SetBounds(12, 70, ColW - 24, 16);
  FEdtShldMin.SetBounds(12, 88, ThirdW, 24);
  FEdtShldMax.SetBounds(16 + ThirdW, 88, ThirdW, 24);
  FEdtShldFreq.SetBounds(20 + ThirdW * 2, 88, ThirdW, 24);

  FLblShldAbd.SetBounds(12, 116, ColW - 24, 16);
  FEdtAbdMax.SetBounds(12, 134, HalfW, 24);
  FEdtAbdFreq.SetBounds(18 + HalfW, 134, HalfW, 24);

  FLblElbowFlex.SetBounds(12, 162, ColW - 24, 16);
  FEdtElbMin.SetBounds(12, 180, ThirdW, 24);
  FEdtElbMax.SetBounds(16 + ThirdW, 180, ThirdW, 24);
  FEdtElbFreq.SetBounds(20 + ThirdW * 2, 180, ThirdW, 24);

  FLblDistalROM.SetBounds(12, 208, ColW - 24, 16);
  FEdtWristMax.SetBounds(12, 226, ThirdW, 24);
  FEdtFingerMax.SetBounds(16 + ThirdW, 226, ThirdW, 24);
  FEdtDistalFreq.SetBounds(20 + ThirdW * 2, 226, ThirdW, 24);

  FBtnStart.SetBounds(12, 256, HalfW, 36);
  FBtnReplay.SetBounds(18 + HalfW, 256, HalfW, 36);

  FGrpVisuals.SetBounds(8, 408, ColW, 186);
  FLblCamPreset.SetBounds(12, 20, HalfW, 16);
  FLblTheme.SetBounds(18 + HalfW, 20, HalfW, 16);
  FCmbCamPreset.SetBounds(12, 38, HalfW, 26);
  FCmbTheme.SetBounds(18 + HalfW, 38, HalfW, 26);

  FLblPitch.SetBounds(12, 72, 45, 18);
  FSpnPitch.SetBounds(60, 68, (HalfW - 52), 24);
  FLblYaw.SetBounds(18 + HalfW, 72, 45, 18);
  FSpnYaw.SetBounds(HalfW + 66, 68, (HalfW - 52), 24);

  FLblRoll.SetBounds(12, 102, 45, 18);
  FSpnRoll.SetBounds(60, 98, (HalfW - 52), 24);
  FLblZoom.SetBounds(18 + HalfW, 102, 58, 18);
  FSpnZoom.SetBounds(HalfW + 79, 98, (HalfW - 65), 24);

  FChkShowTrail.SetBounds(12, 132, ColW - 24, 20);
  FChkShowEnvironment.SetBounds(12, 154, ColW - 24, 20);

  FGrpReadings.SetBounds(8, 602, ColW, 160);
  FLblReadings.SetBounds(12, 20, ColW - 24, 132);

  FBtnSave.SetBounds(8, 770, HalfW, 36);
  FBtnClose.SetBounds(14 + HalfW, 770, HalfW, 36);

  // Center Panel: Viewport + Anthropometry Memo
  AnthroH := 160;
  FPnlViewport.SetBounds(0, 4, CenterW, TotalH - AnthroH - 8);
  FPnlBottomAnthro.SetBounds(0, TotalH - AnthroH, CenterW, AnthroH);
  FGrpAnthro.SetBounds(2, 2, CenterW - 4, AnthroH - 4);
  FMemoAnthro.SetBounds(8, 20, FGrpAnthro.Width - 16, FGrpAnthro.Height - 26);

  // Right Panel: 3 Stacked TeeCharts
  ChartH1 := Round(TotalH * 0.33);
  ChartH2 := Round(TotalH * 0.33);
  ChartH3 := TotalH - ChartH1 - ChartH2;

  FChartShoulder.SetBounds(0, 0, RightW, ChartH1);
  FChartDistal.SetBounds(0, ChartH1, RightW, ChartH2);
  FChartTorque.SetBounds(0, ChartH1 + ChartH2, RightW, ChartH3);
end;

procedure TForm1.ConfigureCharts;
  procedure StyleChart(AChart: TChart; const ATitle, AYTitle: string;
    const AYMin, AYMax, AYInc: Double);
  begin
    AChart.View3D := False;
    AChart.Color := clWhite;
    AChart.BevelOuter := bvNone;
    AChart.Border.Visible := True;
    AChart.Border.Color := RGB(225, 228, 234);
    AChart.BackWall.Brush.Color := clWhite;
    AChart.BackWall.Brush.Style := bsClear;

    AChart.MarginUnits := muPixels;
    AChart.MarginLeft := 6;
    AChart.MarginRight := 10;
    AChart.MarginTop := 4;
    AChart.MarginBottom := 4;

    AChart.Title.Text.Clear;
    AChart.Title.Text.Add(ATitle);
    AChart.Title.Font.Name := 'Segoe UI';
    AChart.Title.Font.Height := -12;
    AChart.Title.Font.Color := RGB(30, 45, 110);
    AChart.Title.Font.Style := [fsBold];

    AChart.Legend.Visible := True;
    AChart.Legend.Alignment := laBottom;
    AChart.Legend.Font.Name := 'Segoe UI';
    AChart.Legend.Font.Height := -11;

    AChart.BottomAxis.Title.Caption := 'Time (s)';
    AChart.BottomAxis.Title.Font.Name := 'Segoe UI';
    AChart.BottomAxis.Title.Font.Height := -11;
    AChart.BottomAxis.LabelsFont.Name := 'Segoe UI';
    AChart.BottomAxis.LabelsFont.Height := -10;
    AChart.BottomAxis.Automatic := False;
    AChart.BottomAxis.Minimum := 0.0;
    AChart.BottomAxis.Maximum := 10.0;
    AChart.BottomAxis.Increment := 1.0;
    AChart.BottomAxis.Grid.Color := RGB(228, 230, 235);

    AChart.LeftAxis.Title.Caption := AYTitle;
    AChart.LeftAxis.Title.Font.Name := 'Segoe UI';
    AChart.LeftAxis.Title.Font.Height := -11;
    AChart.LeftAxis.LabelsFont.Name := 'Segoe UI';
    AChart.LeftAxis.LabelsFont.Height := -10;
    AChart.LeftAxis.Automatic := False;
    AChart.LeftAxis.Minimum := AYMin;
    AChart.LeftAxis.Maximum := AYMax;
    AChart.LeftAxis.Increment := AYInc;
    AChart.LeftAxis.Grid.Color := RGB(228, 230, 235);
  end;

begin
  // Chart 1: Upper Limb Joint Angles
  StyleChart(FChartShoulder, 'Upper Limb Joint Angles', 'Angle (deg)', -40.0, 140.0, 20.0);
  FSeriesShoulderFlex := TLineSeries.Create(Self);
  FSeriesShoulderFlex.ParentChart := FChartShoulder;
  FSeriesShoulderFlex.Title := 'Shoulder Flex';
  FSeriesShoulderFlex.SeriesColor := RGB(215, 45, 45); // Crimson Red
  FSeriesShoulderFlex.LinePen.Width := 2;

  FSeriesShoulderAbd := TLineSeries.Create(Self);
  FSeriesShoulderAbd.ParentChart := FChartShoulder;
  FSeriesShoulderAbd.Title := 'Shoulder Abd';
  FSeriesShoulderAbd.SeriesColor := RGB(35, 110, 215); // Cobalt Blue
  FSeriesShoulderAbd.LinePen.Width := 2;

  FSeriesElbowFlex := TLineSeries.Create(Self);
  FSeriesElbowFlex.ParentChart := FChartShoulder;
  FSeriesElbowFlex.Title := 'Elbow Flex';
  FSeriesElbowFlex.SeriesColor := RGB(34, 155, 75); // Emerald Green
  FSeriesElbowFlex.LinePen.Width := 2;

  // Chart 2: Distal Hand & Finger Angles
  StyleChart(FChartDistal, 'Distal Hand & Finger Articulations', 'Angle (deg)', -20.0, 100.0, 20.0);
  FSeriesWristFlex := TLineSeries.Create(Self);
  FSeriesWristFlex.ParentChart := FChartDistal;
  FSeriesWristFlex.Title := 'Wrist Flex';
  FSeriesWristFlex.SeriesColor := RGB(235, 125, 20); // Amber Orange
  FSeriesWristFlex.LinePen.Width := 2;

  FSeriesFingerMCP := TLineSeries.Create(Self);
  FSeriesFingerMCP.ParentChart := FChartDistal;
  FSeriesFingerMCP.Title := 'Finger MCP';
  FSeriesFingerMCP.SeriesColor := RGB(145, 50, 185); // Purple
  FSeriesFingerMCP.LinePen.Width := 2;

  FSeriesFingerPIP := TLineSeries.Create(Self);
  FSeriesFingerPIP.ParentChart := FChartDistal;
  FSeriesFingerPIP.Title := 'Finger PIP/DIP';
  FSeriesFingerPIP.SeriesColor := RGB(15, 160, 160); // Teal
  FSeriesFingerPIP.LinePen.Width := 2;

  // Chart 3: Coupled Joint Torques
  StyleChart(FChartTorque, 'Coupled Inverse Dynamics Torques', 'Torque (N.m)', -25.0, 25.0, 10.0);
  FSeriesTorqueShld := TLineSeries.Create(Self);
  FSeriesTorqueShld.ParentChart := FChartTorque;
  FSeriesTorqueShld.Title := 'Tau Shoulder';
  FSeriesTorqueShld.SeriesColor := RGB(25, 45, 140); // Navy Blue
  FSeriesTorqueShld.LinePen.Width := 2;

  FSeriesTorqueElbw := TLineSeries.Create(Self);
  FSeriesTorqueElbw.ParentChart := FChartTorque;
  FSeriesTorqueElbw.Title := 'Tau Elbow';
  FSeriesTorqueElbw.SeriesColor := RGB(180, 30, 45); // Deep Red
  FSeriesTorqueElbw.LinePen.Width := 2;
end;

procedure TForm1.SetupPixelFormat;
var
  hHeap: THandle;
  nColors, i: Integer;
  lpPalette: PLogPalette;
  byRedMask, byGreenMask, byBlueMask: Byte;
  nPixelFormat: Integer;
  pfd: TPixelFormatDescriptor;
begin
  FillChar(pfd, SizeOf(pfd), 0);
  with pfd do
  begin
    nSize := SizeOf(pfd);
    nVersion := 1;
    dwFlags := PFD_DRAW_TO_WINDOW or PFD_SUPPORT_OPENGL or PFD_DOUBLEBUFFER;
    iPixelType := PFD_TYPE_RGBA;
    cColorBits := 32;
    cDepthBits := 32;
    iLayerType := PFD_MAIN_PLANE;
  end;

  nPixelFormat := ChoosePixelFormat(FMyDC, @pfd);
  SetPixelFormat(FMyDC, nPixelFormat, @pfd);
  DescribePixelFormat(FMyDC, nPixelFormat, SizeOf(TPixelFormatDescriptor), pfd);

  if (pfd.dwFlags and PFD_NEED_PALETTE) <> 0 then
  begin
    nColors := 1 shl pfd.cColorBits;
    hHeap := GetProcessHeap;
    lpPalette := HeapAlloc(hHeap, 0, SizeOf(TLogPalette) + (nColors * SizeOf(TPaletteEntry)));
    try
      lpPalette^.palVersion := $300;
      lpPalette^.palNumEntries := nColors;
      byRedMask := (1 shl pfd.cRedBits) - 1;
      byGreenMask := (1 shl pfd.cGreenBits) - 1;
      byBlueMask := (1 shl pfd.cBlueBits) - 1;

      for i := 0 to nColors - 1 do
      begin
        lpPalette^.palPalEntry[i].peRed := (((i shr pfd.cRedShift) and byRedMask) * 255) div byRedMask;
        lpPalette^.palPalEntry[i].peGreen := (((i shr pfd.cGreenShift) and byGreenMask) * 255) div byGreenMask;
        lpPalette^.palPalEntry[i].peBlue := (((i shr pfd.cBlueShift) and byBlueMask) * 255) div byBlueMask;
        lpPalette^.palPalEntry[i].peFlags := 0;
      end;
      FMyPalette := CreatePalette(lpPalette^);
    finally
      HeapFree(hHeap, 0, lpPalette);
    end;

    if FMyPalette <> 0 then
    begin
      SelectPalette(FMyDC, FMyPalette, False);
      RealizePalette(FMyDC);
    end;
  end;
end;

procedure TForm1.InitOpenGL;
begin
  FMyDC := GetDC(FPnlViewport.Handle);
  SetupPixelFormat;
  FMyRC := wglCreateContext(FMyDC);
  wglMakeCurrent(FMyDC, FMyRC);

  glClearColor(0.88, 0.90, 0.93, 1.0);
  glClearDepth(1.0);
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);
  glShadeModel(GL_SMOOTH);
  glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST);

  glEnable(GL_LIGHTING);
  glEnable(GL_LIGHT0);
  glEnable(GL_COLOR_MATERIAL);
  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

  glLightfv(GL_LIGHT0, GL_AMBIENT, @light_ambient);
  glLightfv(GL_LIGHT0, GL_DIFFUSE, @light_diffuse);
  glLightfv(GL_LIGHT0, GL_SPECULAR, @mat_specular);
  glLightfv(GL_LIGHT0, GL_POSITION, @light_position);

  glMaterialfv(GL_FRONT, GL_SPECULAR, @mat_specular);
  glMaterialfv(GL_FRONT, GL_SHININESS, @mat_shininess);

  FQuadric := gluNewQuadric;
  gluQuadricNormals(FQuadric, GLU_SMOOTH);

  ResizeOpenGLViewport;
end;

procedure TForm1.GetPhysicalViewportSize(out AWidth, AHeight: Integer);
var
  LogResX, PhysResX: Integer;
  ScaleFactor: Double;
begin
  LogResX := GetDeviceCaps(FMyDC, HORZRES);
  PhysResX := GetDeviceCaps(FMyDC, DESKTOPHORZRES);
  if (LogResX > 0) and (PhysResX > LogResX) then
    ScaleFactor := PhysResX / LogResX
  else
    ScaleFactor := 1.0;

  AWidth := Max(1, Round(FPnlViewport.ClientWidth * ScaleFactor));
  AHeight := Max(1, Round(FPnlViewport.ClientHeight * ScaleFactor));
end;

procedure TForm1.ResizeOpenGLViewport;
var
  PhysW, PhysH: Integer;
  Aspect: Double;
begin
  if (FMyRC = 0) or (not Assigned(FPnlViewport)) then
    Exit;

  wglMakeCurrent(FMyDC, FMyRC);
  GetPhysicalViewportSize(PhysW, PhysH);
  Aspect := PhysW / PhysH;

  glViewport(0, 0, PhysW, PhysH);
  glMatrixMode(GL_PROJECTION);
  glLoadIdentity;
  gluPerspective(28.0, Aspect, 0.1, 25.0);
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity;
end;

procedure TForm1.SetThemeMaterial(const APart: string);
begin
  case FCurrentTheme of
    vtNaturalSkin:
    begin
      if APart = 'joint' then
        glColor3f(0.82, 0.65, 0.54)
      else if APart = 'muscle' then
        glColor3f(0.86, 0.60, 0.52)
      else if APart = 'nail' then
        glColor3f(0.92, 0.78, 0.70)
      else if APart = 'anchor' then
        glColor3f(0.78, 0.62, 0.50)
      else
        glColor3f(0.88, 0.72, 0.60); // Healthy natural human skin
    end;

    vtMusculoskeletal:
    begin
      if APart = 'joint' then
        glColor3f(0.88, 0.88, 0.84) // Articular cartilage / bone head
      else if APart = 'muscle' then
        glColor3f(0.72, 0.18, 0.18) // Biceps/triceps muscle belly crimson
      else if APart = 'nail' then
        glColor3f(0.95, 0.95, 0.92)
      else if APart = 'anchor' then
        glColor3f(0.68, 0.20, 0.20) // Thorax / pectoral muscle
      else
        glColor3f(0.92, 0.90, 0.82); // Ivory humerus/radius cortical bone
    end;

    vtBionicRobot:
    begin
      if APart = 'joint' then
        glColor3f(0.20, 0.22, 0.26) // Carbon graphite joints
      else if APart = 'muscle' then
        glColor3f(0.08, 0.62, 0.90) // Electric cyan actuators / accent rings
      else if APart = 'nail' then
        glColor3f(0.12, 0.14, 0.18)
      else if APart = 'anchor' then
        glColor3f(0.25, 0.28, 0.32)
      else
        glColor3f(0.95, 0.96, 0.98); // Titanium white metallic shell
    end;
  end;
end;

procedure TForm1.DrawFloorGrid;
var
  i: Integer;
  Coord: Double;
begin
  glDisable(GL_LIGHTING);
  glColor3f(0.78, 0.82, 0.86);
  glLineWidth(1.0);

  glBegin(GL_LINES);
  for i := -5 to 5 do
  begin
    Coord := i * 0.20;
    // Lines parallel to X
    glVertex3f(-1.0, -1.05, Coord);
    glVertex3f(1.0, -1.05, Coord);
    // Lines parallel to Z
    glVertex3f(Coord, -1.05, -1.0);
    glVertex3f(Coord, -1.05, 1.0);
  end;
  glEnd;

  glEnable(GL_LIGHTING);
end;

procedure TForm1.DrawAxesTriad;
begin
  glDisable(GL_LIGHTING);
  glLineWidth(2.5);

  glPushMatrix;
  glTranslated(-0.45, -0.90, 0.35);

  glBegin(GL_LINES);
  // X axis (Sagittal / Anterior) - Red
  glColor3f(0.90, 0.20, 0.20);
  glVertex3f(0.0, 0.0, 0.0);
  glVertex3f(0.12, 0.0, 0.0);

  // Y axis (Vertical / Superior) - Green
  glColor3f(0.20, 0.80, 0.20);
  glVertex3f(0.0, 0.0, 0.0);
  glVertex3f(0.0, 0.12, 0.0);

  // Z axis (Coronal / Lateral) - Blue
  glColor3f(0.20, 0.40, 0.95);
  glVertex3f(0.0, 0.0, 0.0);
  glVertex3f(0.0, 0.0, 0.12);
  glEnd;

  glPopMatrix;
  glLineWidth(1.0);
  glEnable(GL_LIGHTING);
end;

procedure TForm1.DrawThoraxAnchor;
begin
  glPushMatrix;
  SetThemeMaterial('anchor');
  // Upper thoracic shoulder girdle contour
  glTranslated(-0.09, 0.02, -0.04);
  glScaled(1.4, 0.9, 1.1);
  gluSphere(FQuadric, 0.055, 20, 20);
  glPopMatrix;

  // Acromioclavicular bone bridge to glenohumeral joint
  glPushMatrix;
  SetThemeMaterial('bone');
  glTranslated(-0.06, 0.02, -0.01);
  glRotated(90.0, 0.0, 1.0, 0.0);
  gluCylinder(FQuadric, 0.022, 0.028, 0.06, 16, 2);
  glPopMatrix;
end;

procedure TForm1.DrawShoulderJoint(const ARadius: Double);
begin
  glPushMatrix;
  SetThemeMaterial('joint');
  gluSphere(FQuadric, ARadius, 28, 28);

  // Deltoid muscle cap contour
  SetThemeMaterial('muscle');
  glPushMatrix;
  glTranslated(0.0, 0.008, 0.0);
  glScaled(1.15, 0.95, 1.15);
  gluSphere(FQuadric, ARadius * 0.92, 24, 24);
  glPopMatrix;

  glPopMatrix;
end;

procedure TForm1.DrawUpperArmSegment(const ALength, ARadProx, ARadDist: Double);
begin
  glPushMatrix;

  // Main humerus cylinder extending along -Y
  glRotated(90.0, 1.0, 0.0, 0.0);
  SetThemeMaterial('bone');
  gluCylinder(FQuadric, ARadProx, ARadDist, ALength, 28, 6);
  glPopMatrix;

  // Biceps / triceps muscle belly profile (ellipsoidal bulge around mid-shaft)
  glPushMatrix;
  glTranslated(0.008, -ALength * 0.42, 0.0);
  glScaled(1.20, ALength * 0.45, 0.95);
  SetThemeMaterial('muscle');
  gluSphere(FQuadric, ARadProx * 0.95, 22, 22);
  glPopMatrix;

  // Distal humeral epicondylar widening near elbow
  glPushMatrix;
  glTranslated(0.0, -ALength * 0.90, 0.0);
  glRotated(90.0, 1.0, 0.0, 0.0);
  SetThemeMaterial('bone');
  gluCylinder(FQuadric, ARadDist * 1.05, ARadDist * 1.15, ALength * 0.10, 24, 2);
  glPopMatrix;
end;

procedure TForm1.DrawElbowJoint(const ARadius: Double);
begin
  glPushMatrix;
  SetThemeMaterial('joint');
  gluSphere(FQuadric, ARadius, 24, 24);

  // Olecranon process prominence at posterior elbow
  glPushMatrix;
  glTranslated(-ARadius * 0.35, 0.0, 0.0);
  glScaled(0.7, 0.8, 0.7);
  gluSphere(FQuadric, ARadius * 0.65, 16, 16);
  glPopMatrix;

  glPopMatrix;
end;

procedure TForm1.DrawForearmSegment(const ALength, ARadProx, ARadDist: Double);
begin
  glPushMatrix;

  // Tapered forearm shaft extending along -Y
  glRotated(90.0, 1.0, 0.0, 0.0);
  SetThemeMaterial('bone');
  gluCylinder(FQuadric, ARadProx, ARadDist, ALength, 26, 6);
  glPopMatrix;

  // Proximal brachioradialis / pronator teres muscle bulge
  glPushMatrix;
  glTranslated(0.006, -ALength * 0.30, 0.0);
  glScaled(1.18, ALength * 0.38, 0.92);
  SetThemeMaterial('muscle');
  gluSphere(FQuadric, ARadProx * 0.88, 20, 20);
  glPopMatrix;

  // Distal radial/ulnar styloid widening near wrist
  glPushMatrix;
  glTranslated(0.0, -ALength * 0.92, 0.0);
  glRotated(90.0, 1.0, 0.0, 0.0);
  SetThemeMaterial('bone');
  gluCylinder(FQuadric, ARadDist * 1.0, ARadDist * 1.12, ALength * 0.08, 22, 2);
  glPopMatrix;
end;

procedure TForm1.DrawWristJoint(const ARadius: Double);
begin
  glPushMatrix;
  glScaled(1.22, 0.85, 1.0);
  SetThemeMaterial('joint');
  gluSphere(FQuadric, ARadius, 20, 20);
  glPopMatrix;
end;

procedure TForm1.DrawMetacarpalPalm(const ALength, AWidth, AThickness: Double);
var
  HalfW, HalfT: Double;
begin
  HalfW := AWidth * 0.5;
  HalfT := AThickness * 0.5;

  SetThemeMaterial('bone');

  // Contoured 3D Metacarpal Palm block (dorsal, palmar, and side surfaces)
  glBegin(GL_QUADS);
  // Anterior / Palmar face
  glNormal3f(0.0, 0.0, 1.0);
  glVertex3f(-HalfW, 0.0, HalfT);
  glVertex3f(HalfW, 0.0, HalfT);
  glVertex3f(HalfW * 0.9, -ALength, HalfT * 0.85);
  glVertex3f(-HalfW * 0.9, -ALength, HalfT * 0.85);

  // Posterior / Dorsal face
  glNormal3f(0.0, 0.0, -1.0);
  glVertex3f(-HalfW, 0.0, -HalfT);
  glVertex3f(-HalfW * 0.9, -ALength, -HalfT * 0.85);
  glVertex3f(HalfW * 0.9, -ALength, -HalfT * 0.85);
  glVertex3f(HalfW, 0.0, -HalfT);

  // Lateral Radial face (Thumb side)
  glNormal3f(-1.0, 0.0, 0.0);
  glVertex3f(-HalfW, 0.0, -HalfT);
  glVertex3f(-HalfW, 0.0, HalfT);
  glVertex3f(-HalfW * 0.9, -ALength, HalfT * 0.85);
  glVertex3f(-HalfW * 0.9, -ALength, -HalfT * 0.85);

  // Medial Ulnar face (Little finger side)
  glNormal3f(1.0, 0.0, 0.0);
  glVertex3f(HalfW, 0.0, -HalfT);
  glVertex3f(HalfW * 0.9, -ALength, -HalfT * 0.85);
  glVertex3f(HalfW * 0.9, -ALength, HalfT * 0.85);
  glVertex3f(HalfW, 0.0, HalfT);
  glEnd;

  // Thenar muscle eminence contour at thumb base
  glPushMatrix;
  glTranslated(-HalfW * 0.65, -ALength * 0.32, HalfT * 0.45);
  glScaled(HalfW * 0.70, ALength * 0.45, HalfT * 0.85);
  SetThemeMaterial('muscle');
  gluSphere(FQuadric, 1.0, 16, 16);
  glPopMatrix;
end;

procedure TForm1.DrawArticulatedHand(
  const AHandLen, AWristFlexDeg, AFingerMCPDeg, AFingerPIPDeg, AFingerDIPDeg: Double
);
var
  PalmLen, PalmW, PalmThick: Double;
  FingerIdx: Integer;
  XOffset, SplayAngle, LenScale: Double;
  RadKnuckle, RadMid, RadDist, RadTip: Double;
  LenProx, LenMid, LenDist: Double;
  ThumbLen, ThumbProxLen, ThumbDistLen: Double;
begin
  DrawWristJoint(0.022);

  // Radiocarpal wrist flexion rotation
  glRotated(AWristFlexDeg, 0.0, 0.0, 1.0);

  PalmLen := AHandLen * 0.44;
  PalmW := 0.068;
  PalmThick := 0.020;

  DrawMetacarpalPalm(PalmLen, PalmW, PalmThick);

  // Move to distal metacarpal finger arch
  glTranslated(0.0, -PalmLen, 0.0);

  // Radii proportions for anatomical fingers
  RadKnuckle := 0.0052;
  RadMid := 0.0044;
  RadDist := 0.0036;
  RadTip := 0.0030;

  // 1. Draw 4 Long Fingers (Index, Middle, Ring, Little) with anatomical length proportions
  for FingerIdx := 0 to 3 do
  begin
    case FingerIdx of
      0: // Index finger
      begin
        XOffset := -0.018;
        SplayAngle := -5.0;
        LenScale := 0.92;
      end;
      1: // Middle finger (longest, central)
      begin
        XOffset := 0.0;
        SplayAngle := 0.0;
        LenScale := 1.00;
      end;
      2: // Ring finger
      begin
        XOffset := 0.016;
        SplayAngle := 4.0;
        LenScale := 0.90;
      end;
    else // Little finger (shortest)
      XOffset := 0.030;
      SplayAngle := 8.0;
      LenScale := 0.76;
    end;

    LenProx := AHandLen * 0.24 * LenScale;
    LenMid := AHandLen * 0.18 * LenScale;
    LenDist := AHandLen * 0.14 * LenScale;

    glPushMatrix;
    glTranslated(XOffset, 0.0, 0.0);
    glRotated(SplayAngle, 0.0, 1.0, 0.0);

    // MCP Knuckle Joint
    SetThemeMaterial('joint');
    gluSphere(FQuadric, RadKnuckle, 14, 14);

    // MCP Flexion
    glRotated(AFingerMCPDeg, 0.0, 0.0, 1.0);

    // Proximal Phalanx
    glPushMatrix;
    glRotated(90.0, 1.0, 0.0, 0.0);
    SetThemeMaterial('bone');
    gluCylinder(FQuadric, RadKnuckle * 0.90, RadMid, LenProx, 12, 2);
    glPopMatrix;

    glTranslated(0.0, -LenProx, 0.0);

    // PIP Joint
    SetThemeMaterial('joint');
    gluSphere(FQuadric, RadMid, 12, 12);

    // PIP Flexion
    glRotated(AFingerPIPDeg, 0.0, 0.0, 1.0);

    // Middle Phalanx
    glPushMatrix;
    glRotated(90.0, 1.0, 0.0, 0.0);
    SetThemeMaterial('bone');
    gluCylinder(FQuadric, RadMid * 0.90, RadDist, LenMid, 12, 2);
    glPopMatrix;

    glTranslated(0.0, -LenMid, 0.0);

    // DIP Joint
    SetThemeMaterial('joint');
    gluSphere(FQuadric, RadDist, 10, 10);

    // DIP Flexion
    glRotated(AFingerDIPDeg, 0.0, 0.0, 1.0);

    // Distal Phalanx
    glPushMatrix;
    glRotated(90.0, 1.0, 0.0, 0.0);
    SetThemeMaterial('bone');
    gluCylinder(FQuadric, RadDist * 0.90, RadTip, LenDist, 10, 2);
    glPopMatrix;

    glTranslated(0.0, -LenDist, 0.0);

    // Rounded Fingertip
    SetThemeMaterial('nail');
    gluSphere(FQuadric, RadTip, 10, 10);

    glPopMatrix;
  end;

  // 2. Draw Thumb (Pollex) with radial opposition and articulation
  ThumbLen := AHandLen * 0.42;
  ThumbProxLen := ThumbLen * 0.55;
  ThumbDistLen := ThumbLen * 0.45;

  glPushMatrix;
  // Positioned at radial side of palm, angled anteriorly (opposition)
  glTranslated(-PalmW * 0.48, PalmLen * 0.55, PalmThick * 0.25);
  glRotated(-38.0, 0.0, 0.0, 1.0); // Abduction angle
  glRotated(28.0, 0.0, 1.0, 0.0);  // Palmar opposition

  // CMC/MCP Thumb Knuckle
  SetThemeMaterial('joint');
  gluSphere(FQuadric, 0.0058, 14, 14);

  // Thumb MCP Flexion
  glRotated(AFingerMCPDeg * 0.75, 0.0, 0.0, 1.0);

  // Proximal Thumb Phalanx
  glPushMatrix;
  glRotated(90.0, 1.0, 0.0, 0.0);
  SetThemeMaterial('bone');
  gluCylinder(FQuadric, 0.0055, 0.0044, ThumbProxLen, 12, 2);
  glPopMatrix;

  glTranslated(0.0, -ThumbProxLen, 0.0);

  // Interphalangeal (IP) Thumb Joint
  SetThemeMaterial('joint');
  gluSphere(FQuadric, 0.0044, 12, 12);

  // IP Flexion
  glRotated(AFingerPIPDeg * 0.80, 0.0, 0.0, 1.0);

  // Distal Thumb Phalanx
  glPushMatrix;
  glRotated(90.0, 1.0, 0.0, 0.0);
  SetThemeMaterial('bone');
  gluCylinder(FQuadric, 0.0042, 0.0034, ThumbDistLen, 10, 2);
  glPopMatrix;

  glTranslated(0.0, -ThumbDistLen, 0.0);

  // Thumb Tip
  SetThemeMaterial('nail');
  gluSphere(FQuadric, 0.0034, 10, 10);

  glPopMatrix;
end;

procedure TForm1.DrawUpperLimb3D(const AState: TArmKinematicsState);
var
  L1, L2, Lh: Double;
  ShldFlexDeg, ShldAbdDeg, ElbFlexDeg: Double;
  ForearmPronDeg, WristFlexDeg: Double;
  FingerMCPDeg, FingerPIPDeg, FingerDIPDeg: Double;
begin
  L1 := FModel.UpperArm.Length;
  L2 := FModel.Forearm.Length;
  Lh := FModel.Hand.Length;

  ShldFlexDeg := RadToDeg(AState.Theta1);
  ShldAbdDeg := RadToDeg(AState.Phi1);
  ElbFlexDeg := RadToDeg(AState.ElbowFlexion);
  ForearmPronDeg := RadToDeg(AState.ForearmPronation);
  WristFlexDeg := RadToDeg(AState.WristFlexion);
  FingerMCPDeg := RadToDeg(AState.FingerMCP);
  FingerPIPDeg := RadToDeg(AState.FingerPIP);
  FingerDIPDeg := RadToDeg(AState.FingerDIP);

  glPushMatrix;

  // Glenohumeral Origin
  glTranslated(0.0, 0.0, 0.0);

  // Draw Thorax / Scapula Anchor
  DrawThoraxAnchor;

  // 1. Glenohumeral 3D Rotations: Abduction in Coronal plane, Flexion in Sagittal plane
  glRotated(ShldAbdDeg, 1.0, 0.0, 0.0); // Coronal Abduction
  glRotated(ShldFlexDeg, 0.0, 0.0, 1.0); // Sagittal Flexion/Extension

  DrawShoulderJoint(0.046);
  DrawUpperArmSegment(L1, 0.038, 0.028);

  // 2. Move to Cubital (Elbow) Joint
  glTranslated(0.0, -L1, 0.0);

  // Cubital Relative Flexion
  glRotated(ElbFlexDeg, 0.0, 0.0, 1.0);

  // Forearm Axial Pronation/Supination
  glRotated(ForearmPronDeg, 0.0, 1.0, 0.0);

  DrawElbowJoint(0.034);
  DrawForearmSegment(L2, 0.029, 0.020);

  // 3. Move to Radiocarpal (Wrist) Joint & Articulated Hand
  glTranslated(0.0, -L2, 0.0);
  DrawArticulatedHand(Lh, WristFlexDeg, FingerMCPDeg, FingerPIPDeg, FingerDIPDeg);

  glPopMatrix;
end;

procedure TForm1.AppendTrajectoryPoint(const AX, AY, AZ: Double);
begin
  if FTrailCount >= Length(FTrail) then
    SetLength(FTrail, Length(FTrail) + 512);

  FTrail[FTrailCount].X := AX;
  FTrail[FTrailCount].Y := AY;
  FTrail[FTrailCount].Z := AZ;
  Inc(FTrailCount);
end;

procedure TForm1.ClearTrajectoryTrail;
begin
  FTrailCount := 0;
  SetLength(FTrail, 512);
end;

procedure TForm1.DrawTrajectoryTrail;
var
  i: Integer;
begin
  if (not FChkShowTrail.Checked) or (FTrailCount < 2) then
    Exit;

  glDisable(GL_LIGHTING);
  glLineWidth(2.2);

  case FCurrentTheme of
    vtBionicRobot:
      glColor3f(0.05, 0.85, 0.98); // Glowing cyan trail
    vtMusculoskeletal:
      glColor3f(0.85, 0.15, 0.20); // Crimson red trail
  else
      glColor3f(0.15, 0.45, 0.90); // Royal blue trail
  end;

  glBegin(GL_LINE_STRIP);
  for i := 0 to FTrailCount - 1 do
    glVertex3f(FTrail[i].X, FTrail[i].Y, FTrail[i].Z);
  glEnd;

  glLineWidth(1.0);
  glEnable(GL_LIGHTING);

  // Draw end-effector contact beacon sphere at current fingertip position
  if FTrailCount > 0 then
  begin
    glPushMatrix;
    glTranslated(FTrail[FTrailCount - 1].X, FTrail[FTrailCount - 1].Y, FTrail[FTrailCount - 1].Z);
    case FCurrentTheme of
      vtBionicRobot:
        glColor3f(0.10, 0.90, 1.0);
      vtMusculoskeletal:
        glColor3f(0.95, 0.20, 0.25);
    else
        glColor3f(0.15, 0.55, 0.95);
    end;
    gluSphere(FQuadric, 0.0055, 12, 12);
    glPopMatrix;
  end;
end;

procedure TForm1.RenderOpenGLScene;
var
  ZoomScale: Double;
begin
  if FMyRC = 0 then
    Exit;

  ResizeOpenGLViewport;
  glClear(GL_COLOR_BUFFER_BIT or GL_DEPTH_BUFFER_BIT);
  glLoadIdentity;

  ZoomScale := Max(0.40, FSpnZoom.Value / 100.0);

  // Position camera in 3D scene
  glTranslated(0.0, -0.15, -2.40 / ZoomScale);
  glRotated(FSpnPitch.Value, 1.0, 0.0, 0.0);
  glRotated(FSpnYaw.Value, 0.0, 1.0, 0.0);
  glRotated(FSpnRoll.Value, 0.0, 0.0, 1.0);

  if FChkShowEnvironment.Checked then
  begin
    DrawFloorGrid;
    DrawAxesTriad;
  end;

  DrawUpperLimb3D(FModel.CurrentState);
  DrawTrajectoryTrail;

  SwapBuffers(FMyDC);
end;

procedure TForm1.UpdateAnthropometryDisplay;
var
  UA, FA, Hand, Comb: TSegmentParams;
  ROM: TUpperLimbROM;
begin
  UA := FModel.UpperArm;
  FA := FModel.Forearm;
  Hand := FModel.Hand;
  Comb := FModel.CombinedForearmHand;
  ROM := FModel.ROM;

  FMemoAnthro.Lines.BeginUpdate;
  try
    FMemoAnthro.Lines.Clear;
    FMemoAnthro.Lines.Add('=== ANTHROPOMETRIC SEGMENT PROPERTIES (Winter / Dempster) ===');
    FMemoAnthro.Lines.Add(Format('%-22s %11s %11s %11s %13s',
      ['Parameter', 'Upper Arm', 'Forearm', 'Hand', 'Comb.FA+Hand']));
    FMemoAnthro.Lines.Add(Format('%-22s %11s %11s %11s %13s', [
      'Length (m)',
      FormatFloat('0.0000', UA.Length, FFormatSettings),
      FormatFloat('0.0000', FA.Length, FFormatSettings),
      FormatFloat('0.0000', Hand.Length, FFormatSettings),
      FormatFloat('0.0000', Comb.Length, FFormatSettings)
    ]));
    FMemoAnthro.Lines.Add(Format('%-22s %11s %11s %11s %13s', [
      'Mass (kg)',
      FormatFloat('0.000', UA.Mass, FFormatSettings),
      FormatFloat('0.000', FA.Mass, FFormatSettings),
      FormatFloat('0.000', Hand.Mass, FFormatSettings),
      FormatFloat('0.000', Comb.Mass, FFormatSettings)
    ]));
    FMemoAnthro.Lines.Add(Format('%-22s %11s %11s %11s %13s', [
      'COM dist from joint (m)',
      FormatFloat('0.00000', UA.COMDistance, FFormatSettings),
      FormatFloat('0.00000', FA.COMDistance, FFormatSettings),
      FormatFloat('0.00000', Hand.COMDistance, FFormatSettings),
      FormatFloat('0.00000', Comb.COMDistance, FFormatSettings)
    ]));
    FMemoAnthro.Lines.Add(Format('%-22s %11s %11s %11s %13s', [
      'Inertia COM (kg.m2)',
      FormatFloat('0.000000', UA.InertiaCOM, FFormatSettings),
      FormatFloat('0.000000', FA.InertiaCOM, FFormatSettings),
      FormatFloat('0.000000', Hand.InertiaCOM, FFormatSettings),
      FormatFloat('0.000000', Comb.InertiaCOM, FFormatSettings)
    ]));
    FMemoAnthro.Lines.Add('');
    FMemoAnthro.Lines.Add('=== CONFIGURED RANGE OF MOTION (ROM) & FREQUENCIES ===');
    FMemoAnthro.Lines.Add(Format('Shoulder Flex: [%.1f, %.1f] deg @ %.2f Hz | Shoulder Abd: [%.1f, %.1f] deg @ %.2f Hz', [
      ROM.ShoulderFlex.MinDeg, ROM.ShoulderFlex.MaxDeg, ROM.ShoulderFlex.FreqHz,
      ROM.ShoulderAbd.MinDeg, ROM.ShoulderAbd.MaxDeg, ROM.ShoulderAbd.FreqHz
    ]));
    FMemoAnthro.Lines.Add(Format('Elbow Flex:    [%.1f, %.1f] deg @ %.2f Hz | Distal (Wrist/Fingers): [%.1f, %.1f] deg @ %.2f Hz', [
      ROM.ElbowFlex.MinDeg, ROM.ElbowFlex.MaxDeg, ROM.ElbowFlex.FreqHz,
      ROM.WristFlex.MinDeg, ROM.WristFlex.MaxDeg, ROM.WristFlex.FreqHz
    ]));
  finally
    FMemoAnthro.Lines.EndUpdate;
  end;
end;

procedure TForm1.UpdateReadingsDisplay(const AState: TArmKinematicsState);
var
  ShldFlexDeg, ShldAbdDeg, ElbwDeg, WrDeg, McpDeg: Double;
begin
  ShldFlexDeg := RadToDeg(AState.Theta1);
  ShldAbdDeg := RadToDeg(AState.Phi1);
  ElbwDeg := RadToDeg(AState.ElbowFlexion);
  WrDeg := RadToDeg(AState.WristFlexion);
  McpDeg := RadToDeg(AState.FingerMCP);

  FLblReadings.Caption :=
    Format('%-11s %9s s',    ['Time',       FormatFloat('0.000', AState.Time, FFormatSettings)]) + sLineBreak +
    Format('%-11s %9s deg',  ['Shld Flex',  FormatFloat('0.00', ShldFlexDeg, FFormatSettings)]) + sLineBreak +
    Format('%-11s %9s deg',  ['Shld Abd',   FormatFloat('0.00', ShldAbdDeg, FFormatSettings)]) + sLineBreak +
    Format('%-11s %9s deg',  ['Elbow Flex', FormatFloat('0.00', ElbwDeg, FFormatSettings)]) + sLineBreak +
    Format('%-11s %9s deg',  ['Wrist/MCP',  FormatFloat('0.00', WrDeg, FFormatSettings) + '/' + FormatFloat('0.0', McpDeg, FFormatSettings)]) + sLineBreak +
    Format('%-11s %9s N.m',  ['Tau Shld',   FormatFloat('0.000', AState.TauShoulder, FFormatSettings)]) + sLineBreak +
    Format('%-11s %9s N.m',  ['Tau Elbw',   FormatFloat('0.000', AState.TauElbow, FFormatSettings)]) + sLineBreak +
    Format('%-11s %9s J',    ['Energy',     FormatFloat('0.0000', AState.TotalEnergy, FFormatSettings)]) + sLineBreak +
    Format('%-11s %7s,%7s,%7s m', ['Hand Tip',
      FormatFloat('0.00', AState.HandTipX, FFormatSettings),
      FormatFloat('0.00', AState.HandTipY, FFormatSettings),
      FormatFloat('0.00', AState.HandTipZ, FFormatSettings)
    ]);
end;

procedure TForm1.ClearAllCharts;
begin
  FSeriesShoulderFlex.Clear;
  FSeriesShoulderAbd.Clear;
  FSeriesElbowFlex.Clear;

  FSeriesWristFlex.Clear;
  FSeriesFingerMCP.Clear;
  FSeriesFingerPIP.Clear;

  FSeriesTorqueShld.Clear;
  FSeriesTorqueElbw.Clear;
end;

procedure TForm1.AppendChartPoint(const AState: TArmKinematicsState);
begin
  FSeriesShoulderFlex.AddXY(AState.Time, RadToDeg(AState.Theta1));
  FSeriesShoulderAbd.AddXY(AState.Time, RadToDeg(AState.Phi1));
  FSeriesElbowFlex.AddXY(AState.Time, RadToDeg(AState.ElbowFlexion));

  FSeriesWristFlex.AddXY(AState.Time, RadToDeg(AState.WristFlexion));
  FSeriesFingerMCP.AddXY(AState.Time, RadToDeg(AState.FingerMCP));
  FSeriesFingerPIP.AddXY(AState.Time, RadToDeg(AState.FingerPIP));

  FSeriesTorqueShld.AddXY(AState.Time, AState.TauShoulder);
  FSeriesTorqueElbw.AddXY(AState.Time, AState.TauElbow);
end;

procedure TForm1.ApplyROMFromInputs;
var
  ROM: TUpperLimbROM;
  function SafeFloat(const AText: string; const ADef: Double): Double;
  begin
    Result := StrToFloatDef(StringReplace(AText, ',', '.', [rfReplaceAll]), ADef);
  end;
begin
  ROM := FModel.ROM;

  ROM.ShoulderFlex.MinDeg := SafeFloat(FEdtShldMin.Text, -25.0);
  ROM.ShoulderFlex.MaxDeg := SafeFloat(FEdtShldMax.Text, 85.0);
  ROM.ShoulderFlex.FreqHz := SafeFloat(FEdtShldFreq.Text, 0.50);

  ROM.ShoulderAbd.MinDeg := 0.0;
  ROM.ShoulderAbd.MaxDeg := SafeFloat(FEdtAbdMax.Text, 35.0);
  ROM.ShoulderAbd.FreqHz := SafeFloat(FEdtAbdFreq.Text, 0.25);

  ROM.ElbowFlex.MinDeg := SafeFloat(FEdtElbMin.Text, 10.0);
  ROM.ElbowFlex.MaxDeg := SafeFloat(FEdtElbMax.Text, 125.0);
  ROM.ElbowFlex.FreqHz := SafeFloat(FEdtElbFreq.Text, 0.75);

  ROM.WristFlex.MinDeg := -15.0;
  ROM.WristFlex.MaxDeg := SafeFloat(FEdtWristMax.Text, 40.0);
  ROM.WristFlex.FreqHz := SafeFloat(FEdtDistalFreq.Text, 1.00);

  ROM.FingerMCP.MinDeg := 0.0;
  ROM.FingerMCP.MaxDeg := SafeFloat(FEdtFingerMax.Text, 80.0);
  ROM.FingerMCP.FreqHz := SafeFloat(FEdtDistalFreq.Text, 1.00);

  FModel.ROM := ROM;
end;

procedure TForm1.OnParamChange(Sender: TObject);
var
  MassVal, HeightVal: Double;
  function SafeFloat(const AText: string; const ADef: Double): Double;
  begin
    Result := StrToFloatDef(StringReplace(AText, ',', '.', [rfReplaceAll]), ADef);
  end;
begin
  if FIsRunning or (not Assigned(FTimerSim)) then
    Exit;

  MassVal := SafeFloat(FEdtMass.Text, 70.0);
  HeightVal := SafeFloat(FEdtHeight.Text, 170.0);

  ApplyROMFromInputs;
  FModel.UpdateAnthropometry(MassVal, HeightVal);

  ClearTrajectoryTrail;
  AppendTrajectoryPoint(
    FModel.CurrentState.HandTipX,
    FModel.CurrentState.HandTipY,
    FModel.CurrentState.HandTipZ
  );

  UpdateAnthropometryDisplay;
  UpdateReadingsDisplay(FModel.CurrentState);
  RenderOpenGLScene;
end;

procedure TForm1.OnModeChange(Sender: TObject);
begin
  case FCmbMode.ItemIndex of
    1: FModel.Mode := smSinusoidalRectified;
    2: FModel.Mode := smPassiveDamped;
    3: FModel.Mode := smPassiveIdeal;
  else
    FModel.Mode := smSinusoidalSmooth;
  end;

  OnParamChange(nil);
end;

procedure TForm1.OnCamPresetChange(Sender: TObject);
begin
  case FCmbCamPreset.ItemIndex of
    1: // Hand Robot Closeup
    begin
      FSpnPitch.Value := 10;
      FSpnYaw.Value := -20;
      FSpnRoll.Value := 0;
      FSpnZoom.Value := 220;
    end;
    2: // Sagittal Plane (Lateral view)
    begin
      FSpnPitch.Value := 0;
      FSpnYaw.Value := -90;
      FSpnRoll.Value := 0;
      FSpnZoom.Value := 100;
    end;
    3: // Coronal Plane (Anterior-Posterior view)
    begin
      FSpnPitch.Value := 0;
      FSpnYaw.Value := 0;
      FSpnRoll.Value := 0;
      FSpnZoom.Value := 100;
    end;
  else // Full Upper Limb 3D
    FSpnPitch.Value := 15;
    FSpnYaw.Value := -35;
    FSpnRoll.Value := 0;
    FSpnZoom.Value := 100;
  end;

  RenderOpenGLScene;
end;

procedure TForm1.OnThemeChange(Sender: TObject);
begin
  case FCmbTheme.ItemIndex of
    1: FCurrentTheme := vtMusculoskeletal;
    2: FCurrentTheme := vtBionicRobot;
  else
    FCurrentTheme := vtNaturalSkin;
  end;

  RenderOpenGLScene;
end;

procedure TForm1.OnCameraSpinChange(Sender: TObject);
begin
  if not Assigned(FTimerSim) then
    Exit;
  RenderOpenGLScene;
end;

procedure TForm1.OnStartClick(Sender: TObject);
begin
  if FIsRunning then
  begin
    FTimerSim.Enabled := False;
    FIsRunning := False;
    FIsReplaying := False;
    FBtnStart.Caption := 'Start';
    Exit;
  end;

  OnParamChange(nil);
  ClearAllCharts;
  ClearTrajectoryTrail;

  AppendChartPoint(FModel.CurrentState);
  AppendTrajectoryPoint(
    FModel.CurrentState.HandTipX,
    FModel.CurrentState.HandTipY,
    FModel.CurrentState.HandTipZ
  );

  FIsRunning := True;
  FIsReplaying := False;
  FBtnStart.Caption := 'Stop';
  FTimerSim.Enabled := True;
end;

procedure TForm1.OnReplayClick(Sender: TObject);
begin
  if FModel.HistoryCount <= 1 then
    Exit;

  FTimerSim.Enabled := False;
  ClearAllCharts;
  ClearTrajectoryTrail;
  FReplayIndex := 0;
  FIsReplaying := True;
  FIsRunning := True;
  FBtnStart.Caption := 'Stop';
  FTimerSim.Enabled := True;
end;

procedure TForm1.OnTimerTick(Sender: TObject);
var
  CurState: TArmKinematicsState;
begin
  if FIsReplaying then
  begin
    if FReplayIndex < FModel.HistoryCount then
    begin
      CurState := FModel.GetHistoryPoint(FReplayIndex);
      UpdateReadingsDisplay(CurState);
      AppendChartPoint(CurState);
      AppendTrajectoryPoint(CurState.HandTipX, CurState.HandTipY, CurState.HandTipZ);
      RenderOpenGLScene;
      Inc(FReplayIndex);
    end
    else
    begin
      FTimerSim.Enabled := False;
      FIsRunning := False;
      FIsReplaying := False;
      FBtnStart.Caption := 'Start';
    end;
    Exit;
  end;

  FModel.Step(0.02);
  CurState := FModel.CurrentState;

  UpdateReadingsDisplay(CurState);
  AppendChartPoint(CurState);
  AppendTrajectoryPoint(CurState.HandTipX, CurState.HandTipY, CurState.HandTipZ);
  RenderOpenGLScene;

  // Stop automatically at 10 seconds of simulation
  if CurState.Time >= 9.999 then
  begin
    FTimerSim.Enabled := False;
    FIsRunning := False;
    FBtnStart.Caption := 'Start';
  end;
end;

procedure TForm1.OnSaveDataClick(Sender: TObject);
var
  SaveDlg: TSaveDialog;
  SL: TStringList;
  i: Integer;
  S: TArmKinematicsState;
begin
  SaveDlg := TSaveDialog.Create(nil);
  try
    SaveDlg.Title := 'Save Simulation Trajectory Data (Assignment 2)';
    SaveDlg.Filter := 'CSV Files (*.csv)|*.csv|Text Files (*.txt)|*.txt';
    SaveDlg.DefaultExt := 'csv';
    SaveDlg.FileName := 'upper_limb_assignment2_trajectory.csv';

    if SaveDlg.Execute then
    begin
      SL := TStringList.Create;
      try
        SL.Add(
          'Time_s,ShoulderFlex_deg,ShoulderAbd_deg,ElbowFlex_deg,' +
          'ForearmPron_deg,WristFlex_deg,FingerMCP_deg,FingerPIP_deg,FingerDIP_deg,' +
          'TauShoulder_Nm,TauElbow_Nm,TotalEnergy_J,HandTipX_m,HandTipY_m,HandTipZ_m'
        );

        for i := 0 to FModel.HistoryCount - 1 do
        begin
          S := FModel.GetHistoryPoint(i);
          SL.Add(Format(
            '%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.6f,%.4f,%.4f,%.4f',
            [
              S.Time,
              RadToDeg(S.Theta1),
              RadToDeg(S.Phi1),
              RadToDeg(S.ElbowFlexion),
              RadToDeg(S.ForearmPronation),
              RadToDeg(S.WristFlexion),
              RadToDeg(S.FingerMCP),
              RadToDeg(S.FingerPIP),
              RadToDeg(S.FingerDIP),
              S.TauShoulder,
              S.TauElbow,
              S.TotalEnergy,
              S.HandTipX,
              S.HandTipY,
              S.HandTipZ
            ],
            FFormatSettings
          ));
        end;
        SL.SaveToFile(SaveDlg.FileName);
      finally
        SL.Free;
      end;
    end;
  finally
    SaveDlg.Free;
  end;
end;

procedure TForm1.OnCloseClick(Sender: TObject);
begin
  Close;
end;

procedure TForm1.FormResize(Sender: TObject);
begin
  UpdateResponsiveLayout;
  ResizeOpenGLViewport;
  RenderOpenGLScene;
end;

procedure TForm1.OnViewportResize(Sender: TObject);
begin
  ResizeOpenGLViewport;
  RenderOpenGLScene;
end;

procedure TForm1.OnViewportMouseDown(Sender: TObject; Button: TMouseButton;
  Shift: TShiftState; X, Y: Integer);
begin
  if Button = mbLeft then
  begin
    FIsMouseDragging := True;
    FPrevMouseX := X;
    FPrevMouseY := Y;
  end;
end;

procedure TForm1.OnViewportMouseMove(Sender: TObject; Shift: TShiftState; X, Y: Integer);
var
  dx, dy, NewYaw: Integer;
begin
  if FIsMouseDragging then
  begin
    dx := X - FPrevMouseX;
    dy := Y - FPrevMouseY;

    NewYaw := FSpnYaw.Value + dx;
    while NewYaw > 180 do
      NewYaw := NewYaw - 360;
    while NewYaw < -180 do
      NewYaw := NewYaw + 360;
    FSpnYaw.Value := NewYaw;

    FSpnPitch.Value := Max(-89, Min(89, FSpnPitch.Value + dy));

    FPrevMouseX := X;
    FPrevMouseY := Y;
    RenderOpenGLScene;
  end;
end;

procedure TForm1.OnViewportMouseUp(Sender: TObject; Button: TMouseButton;
  Shift: TShiftState; X, Y: Integer);
begin
  if Button = mbLeft then
    FIsMouseDragging := False;
end;

procedure TForm1.FormMouseWheel(Sender: TObject; Shift: TShiftState;
  WheelDelta: Integer; MousePos: TPoint; var Handled: Boolean);
begin
  if WheelDelta > 0 then
    FSpnZoom.Value := Min(400, FSpnZoom.Value + 10)
  else if WheelDelta < 0 then
    FSpnZoom.Value := Max(40, FSpnZoom.Value - 10);

  RenderOpenGLScene;
  Handled := True;
end;

end.