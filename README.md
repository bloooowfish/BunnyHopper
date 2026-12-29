# Leap of Faith Prototype

FFXIV 골드 소서 점프 퍼즐 G.A.T.E. 실시간 경로 표시, 자동 이동 실험, 패킷 기록용 PoC Dalamud 플러그인.

> 실험 목적의 프로젝트이며 동작과 내부 구조는 예고 없이 변경될 수 있습니다. 자동 이동 실험은 레거시 이동 모드를 기준으로 동작합니다.

## 명령어

| 명령어 | 동작 |
| --- | --- |
| `/lof` | 메인 창 열기/닫기 |
| `/lof overlay` | 3D 경로 오버레이 표시 전환 |
| `/lof hud` | 컴팩트 HUD 표시 전환 |
| `/lof auto` | 자동 이동 시작/정지 |
| `/lof step` | 다음 한 동작만 자동 실행 |
| `/lof stop` | 자동 이동 정지 |
| `/lof replan` | 현재 위치 기준 경로 재계산 |
| `/lofcap [start\|stop]` | 패킷 수동 기록 시작/종료 (인자 생략 시 창 전환) |

## Custom repository URL

```text
https://raw.githubusercontent.com/bloooowfish/MyPluginMaster/refs/heads/main/repo.json
```

## Build

```powershell
dotnet build .\src\LeapOfFaith.Recorder\LeapOfFaith.Recorder.csproj -c Release -p:Platform=x64
dotnet test .\LeapOfFaithResearch.sln -c Release
```
