# 단일 리프트팬 드론 엔지니어링 설계 (설계 v1)

기존 `sizing_v0.py`와 6자유도 시뮬레이터(`sim/`) 위에 질량·구조·전원 설계를 얹고, 그 결과를 시뮬레이터에 다시 넣어 확인한 작업이다.
범위는 비행체 자체의 구조·추진·전원·질량·안정성이다. 화물은 고정 질량 10 kg로만 다룬다.

## 실행 순서

```
python design/mass_budget.py    # 2단계 → mass_budget.md, out/mass_items.csv
python design/structures.py     # 3단계 → structures.md
python design/powertrain.py     # 4단계 → powertrain.md
python design/revalidate.py     # 5단계 → revalidation.md, results/design_v1/ (약 1분)
```

배치 기준값은 `geometry.py`, 시뮬레이터에 넣는 기체 객체는 `vehicle_v1.make_vehicle()`이 만든다. 기존 `sim/` 코드는 고치지 않았다.

## 설계 v1 요약

| 항목 | 값 |
|---|---|
| MTOW / 자체중량 / 화물 / 배터리 | 50.6 / 23.8 / 10 / 16.8 kg |
| 팬 | 지름 0.60 m, 9깃 CFRP, 호버 3 530 rpm, 덕트 높이 0.30 m |
| 날개 | 1.45 m2, 스팬 3.37 m, 실속 20 m/s |
| 배터리 | Molicel P45B 24S8P (좌·우 24S4P 두 팩), 3.1 kWh |
| 모터 / ESC | 직결 외전형 피크 약 45 N·m, KV 약 74 / 100 V급 피크 450 A 이상 |
| 호버 / 순항 전력 | 15.1 kW / 3.6 kW (28 m/s) |
| 항속 | 호버 120 s 후 순항 31분, 53 km (예비 10 % 제외) |
| 구조 | 검토 11개 부위 극한 MS 0.15 이상. 날개 굽힘은 덕트 앞뒤 관통보로 전달 |
| 바람 한계 (호버) | 정풍 12 m/s 양호, 측풍 4 m/s 양호, 측풍·배풍 8 m/s 롤 권한 부족 |

## 가장 중요한 결론 세 가지

1. 원래 가정 35 kg는 화물 10 kg로는 성립하지 않는다. 착륙 직전(배터리 잔량 15 %) 출력을 맞추려면 팩이 커져 MTOW가 50 kg대가 된다.
2. CG 높이가 천이 안정성을 좌우한다. 무거운 짐을 낮게 두면 상면 흡입 운동량 항력의 팔이 길어져 감속 천이에서 기수가 들린다.
3. 측풍 호버의 롤 권한 부족은 설계 v1에서도 그대로다. 다음 설계 반복의 첫 과제다.
