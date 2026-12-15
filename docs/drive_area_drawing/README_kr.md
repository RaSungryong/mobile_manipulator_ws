# 주행영역 설계도 (타임하이테크, 2025-12-10) — DWG 를 읽어 다시 만든 것

원본은 `docs/2025.12.10_타임하이테크 주행영역 설계 초안.dwg` (AutoCAD 2018 형식, 도면 번호
THI-20251210-001 ~ 003) 였다. 2026-12-15 에 그 파일의 도형을 직접 읽어서 다른 형식으로 다시 만들고,
사용자 지시로 원본 DWG 는 작업 폴더에서 지웠다. **원본은 git 기록에 남아 있다** (커밋 `43ab233` 에서 추가됨):

```bash
git show 43ab233:"docs/2025.12.10_타임하이테크 주행영역 설계 초안.dwg" > drive_area_original.dwg
```

## 파일

| 파일 | 내용 |
|---|---|
| `drive_area_design_20251210.dxf` | CAD 용. DXF R12 (AC1009), 글자는 cp949 (`$DWGCODEPAGE ANSI_949`). 단위 mm, 좌표는 원본 모델 공간 그대로 |
| `drive_area_design_20251210.pdf` | 보는 용도. 벡터 PDF, 시트당 한 쪽 (A3 가로) |
| `drive_area_design_20251210_sheet1.png` | 시트 1 (THI-20251210-001): 상판 (8 mm 철판) 분할 |
| `drive_area_design_20251210_sheet2.png` | 시트 2 (THI-20251210-002): 프레임 모듈 9개, 60×60×3.2 사각파이프, M10 레벨 조절자, 치수 |
| `drive_area_design_20251210_sheet3.png` | 시트 3 (THI-20251210-003): 프레임과 상판을 겹친 평면도, 측면도 |
| `drive_area_entities.json.gz` | DWG 에서 읽은 도형 전체 (위 파일들의 재료). 스플라인의 제어점과 매듭값도 그대로 들어 있다 |
| `make_drawing.py` | 위 파일들을 만드는 스크립트. `python3 make_drawing.py` 는 json 에서 다시 만들고, `--from-dwg 파일` 은 DWG 를 다시 읽는다 (읽는 코드는 `docs/discussions/tag_layout_revision/dwg_read_*.py`) |

## 옮겨진 것

원본 DWG 의 객체 10215개 가운데 그림을 이루는 것은 모델 공간의 도형이고, 전부 옮겼다.

| 원본 (모델 공간) | 개수 | DXF 에서 |
|---|---|---|
| 선 (LINE) | 5208 | LINE 5208 |
| 호 (ARC) | 2280 | ARC 2280 |
| 스플라인 (SPLINE, 3차) | 1080 | POLYLINE 1080 (오차 0.02 mm 이하로 꺾은선화. 레벨 조절자의 작은 곡선들이다) |
| 시트 테두리 (LWPOLYLINE) | 3 | POLYLINE 3 |
| 한 줄 글자 (TEXT) | 60 | TEXT 60 |
| 여러 줄 글자 (MTEXT) | 14 | TEXT 15 (줄마다 하나. 글꼴 지정 같은 서식 코드는 뺐다) |
| 치수 (선형 DIMENSION) | 39 | DIMENSION 39 + 치수 블록 39개 (`*D1` ~ `*D39`), 화살표 블록 `_OPEN30` |

- 치수값: 8, 62, 200, 355, 417, 1250, 1370, 1487.5, 1500, 1610, 2520, 2975, 3000, 3110, 5950, 7200, 8910, 9110.
- 레이어와 색은 유지했다. R12 는 레이어 이름에 한글, 공백, 점을 쓸 수 없어서 이름만 바꿨다:
  `1. DIMENSION` → `1__DIMENSION`, `2. CENTER` → `2__CENTER`, `중심선` → `CENTER_KR`, `Object` → `OBJECT`.
- 중심선 레이어(`2. CENTER`)의 선종류 CENTER2 는 유지했다.

## 옮겨지지 않은 것

- **쓰이지 않는 블록 정의.** 원본에는 모델 공간에 놓이지 않은 블록이 들어 있었다: `표제란 (A3)`, `LOGO (A3)`
  (글자 "WOO - IL INDUSTRY Co., Ltd."), 이름이 숫자인 부품 블록 6개, `_OPEN`, `ASM_FREC`. 그림에는 나오지 않는다.
  도형 자체는 `drive_area_entities.json.gz` 에 있다.
- **종이 공간 배치(layout) 3개와 인쇄 설정.** 원본의 배치에는 도형이 없었다.
- **글꼴.** 원본은 Gulim, 굴림, simplex + whgtxt 를 썼다. DXF 의 한글 글자는 `KOR` 스타일 (simplex.shx + whgtxt.shx),
  PDF 는 고딕체로 그렸다. 글자 폭이 원본과 조금 다를 수 있다.
- **치수 스타일.** 치수는 원본에 그려진 모양(치수 블록)과 정의점을 그대로 옮겼다. CAD 에서 치수를 고치면 그
  프로그램의 기본 스타일로 다시 그려진다.
- **선종류 축척.** 원본의 전체 축척(LTSCALE)은 읽지 못했다. 30 으로 가정했고 중심선의 점선 간격이 원본과 다를 수 있다.
- **선 굵기**, 그리고 모델 공간에서 쓰이지 않은 레이어 16개와 선종류들.

## 확인한 것

- DXF 에 쓴 도형 수가 DWG 에서 읽은 수와 같다 (위 표).
- DXF 를 LibreOffice Draw 로 열어 세 시트의 도형, 치수, 한글 글자("8mm 철판")가 나오는 것을 봤다.
- PDF / PNG 를 눈으로 확인했다. 시트 1, 2 는 2026-12-15 에 태그 배치 논의에서 쓴 그림
  (`docs/discussions/tag_layout_revision/05_drawing_sheet*.png`) 과 같은 내용이다.
- **AutoCAD 로는 열어 보지 않았다** (이 PC 에 없다). R12 형식은 AutoCAD 와 대부분의 CAD 가 읽는 형식이지만,
  직접 써서 만든 파일이므로 처음 열 때 한 번 확인이 필요하다.
