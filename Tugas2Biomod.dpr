program Tugas2Biomod;

uses
  Vcl.Forms,
  uUpperLimbModel in 'uUpperLimbModel.pas',
  uMainApp in 'uMainApp.pas' {Form1};

{$R *.res}

begin
  Application.Initialize;
  Application.MainFormOnTaskbar := True;
  Application.CreateForm(TForm1, Form1);
  Application.Run;
end.
