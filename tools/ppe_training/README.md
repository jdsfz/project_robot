# B 파트 PPE 검출 학습 도구

사람(`person`)·안전모 안 쓴 머리(`head`)·안전모 쓴 머리(`helmet`)를 검출하는 RF-DETR 모델을 학습합니다. 근거와 선택 이유는 [B 상세설계서 6.4절](../../docs/parts/B_영상인식_대상관리/상세설계서.md)에 있습니다.

데이터셋, 학습 결과, 가중치는 git에 넣지 않습니다. 기본 위치는 `~/datasets/`, `~/ppe_runs/`입니다.

## 환경

ROS가 쓰는 시스템 Python과 분리한 가상환경을 씁니다 (12-13 구성).

    python3 -m venv ~/venvs/ppe-train
    ~/venvs/ppe-train/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
    ~/venvs/ppe-train/bin/pip install "rfdetr[train,loggers]"   # train 없이 설치하면 학습 시 pytorch_lightning이 없다고 실패

12-13 확인: torch 2.11.0+cu128, rfdetr 1.13.2, RTX 3060에서 CUDA 사용 가능. 합성 자료(학습 64장) 1 epoch 시험 학습이 약 21초에 끝나고 체크포인트가 저장됨.

## 1. 학습 파이프라인 점검 (합성 자료)

공개 데이터셋을 받기 전에 학습이 GPU에서 끝까지 도는지만 확인합니다. 합성 자료라 결과 수치는 의미가 없습니다.

    V=~/venvs/ppe-train/bin/python
    $V tools/ppe_training/make_smoke_dataset.py --dst ~/datasets/ppe_smoke_raw
    $V tools/ppe_training/prepare_dataset.py --src ~/datasets/ppe_smoke_raw --dst ~/datasets/ppe_smoke --mapping identity
    $V tools/ppe_training/train.py --data ~/datasets/ppe_smoke --out ~/ppe_runs/smoke --smoke

## 2. 공개 데이터셋 받기 (Hardhat 원본)

Hard Hat Workers의 원본인 Harvard Dataverse "Hardhat"(doi:10.7910/DVN/7CBGOS, CC0 1.0)을 받습니다. 로그인이 필요 없습니다. Roboflow 사본은 판마다 클래스가 다르고(예: v14는 helmet을 head로 합침) 계정이 필요해서 쓰지 않습니다.

    mkdir -p ~/datasets/hardhat_original/download && cd ~/datasets/hardhat_original/download
    curl -L -o Hardhat.rar https://dataverse.harvard.edu/api/access/datafile/3344658
    md5sum Hardhat.rar    # 740824992600bb8983c7cc08516742ef

RAR 압축은 `unrar`나 `7z`로 `~/datasets/hardhat_original/extracted/`에 풉니다. 둘 다 없으면 `~/venvs/ppe-train/bin/pip install libarchive-c`로 libarchive를 써서 풉니다. 풀면 `Hardhat/{Train,Test}/{JPEGImage,Annotation}`(Pascal VOC)가 나옵니다.

## 3. COCO로 바꾸고 B 라벨로 바꾸기

    $V tools/ppe_training/voc_to_coco.py --src ~/datasets/hardhat_original/extracted/Hardhat --dst ~/datasets/hardhat_coco
    $V tools/ppe_training/prepare_dataset.py --src ~/datasets/hardhat_coco --dst ~/datasets/ppe_b_v1 --mapping hardhat

| 매핑 | 원본 클래스 → B 클래스 |
|---|---|
| `hardhat` (기본) | `head`→`head`, `helmet`→`helmet`. `person`·`others`는 버림 |
| `hardhat_person` | `head`·`helmet`·`person` 모두 |
| `shwd` (SHWD) | `hat`→`helmet`, `person`(안전모 안 쓴 머리)→`head` |

Hardhat 원본의 `person` 박스는 616개뿐이고 대부분 사진에서 사람이 라벨되어 있지 않습니다. 이대로 학습하면 사람을 배경으로 배우기 때문에 기본 매핑에서는 버리고, 사람 검출은 COCO 사전학습 모델을 따로 씁니다(상세설계서 6.4절). 버린 박스 개수는 출력되니 출처 기록에 남깁니다.

## 4. 학습

    $V tools/ppe_training/train.py --data ~/datasets/ppe_b_v1 --out ~/ppe_runs/rfdetr_s_v1 --epochs 30

기본은 RF-DETR Small, batch 4 × 누적 4(유효 배치 16)입니다. GPU 메모리가 부족하면 `--batch-size 2 --grad-accum 8`로 줄입니다.

평가 지표(T-B-02·09)는 공개 자료가 아니라 직접 촬영한 평가 세션으로만 냅니다(상세설계서 6.4절).

## 5. 평가

    $V tools/ppe_training/evaluate.py --weights ~/ppe_runs/rfdetr_s_v1/checkpoint_best_ema.pth --data ~/datasets/ppe_b_v1 --split test

클래스별 COCO AP와 신뢰도 기준(기본 0.3·0.5·0.7)별 정밀도·재현율을 출력합니다. 공개 자료 점수는 참고용입니다.

## 6. 사람별 안전모 판정 파일럿 (12-14)

사람 검출(COCO 사전학습) → 머리 검출(`rfdetr_s_v1`) → 사람-머리 연결 → 사람별 WORN/NOT_WORN/UNKNOWN을 이미지나 영상에 돌려 봅니다. 설정은 `src/robot_perception/config/perception.yaml`의 `recognition` 절을 그대로 읽습니다. 연결 규칙은 [B 상세설계서 6.2절](../../docs/parts/B_영상인식_대상관리/상세설계서.md#62-사람과-ppe-연결)에 있습니다.

    # 공개 자료 test에서 1인 20장 + 다인 20장, 정답 머리 박스와 비교
    $V tools/ppe_training/run_pipeline.py --images ~/datasets/ppe_b_v1/test \
        --gt ~/datasets/ppe_b_v1/test/_annotations.coco.json \
        --pick-single 20 --pick-multi 20 --out ~/ppe_runs/pipeline_1214
    # 영상은 N 프레임마다 하나
    $V tools/ppe_training/run_pipeline.py --video clip.mp4 --every 5 --out ~/ppe_runs/pipeline_clip

결과 폴더에는 판정을 그린 이미지(`images/`), 사람별 CSV(`people.csv`), 요약(`summary.txt`)이 남습니다. 그림에서 초록은 WORN, 빨강은 NOT_WORN, 노랑은 UNKNOWN(사유 표시)입니다. 사람에 붙은 머리는 사람 박스 위쪽 가운데와 선으로 잇고, 모호해서 못 붙인 머리는 자홍색, 어느 사람에도 안 붙은 머리는 회색입니다. 공개 자료에는 사람 정답이 없으므로, 누구의 머리인지가 맞는지는 그림을 보고 확인합니다.

## 7. YOLO11n 비교 학습 (Pi 5 부하 비교용)

RF-DETR과 섞이지 않게 별도 가상환경을 씁니다. `head`·`helmet`만 학습합니다. Ultralytics YOLO11은 AGPL-3.0이라, 실제로 채택하려면 팀에 다시 알려야 합니다.

    python3 -m venv ~/venvs/yolo
    ~/venvs/yolo/bin/pip install torch==2.11.0 torchvision --index-url https://download.pytorch.org/whl/cu128
    ~/venvs/yolo/bin/pip install ultralytics
    ~/venvs/yolo/bin/yolo settings sync=False
    python3 tools/ppe_training/prepare_yolo.py --src ~/datasets/ppe_b_v1 --dst ~/datasets/ppe_b_v1_yolo
    mkdir -p ~/ppe_runs/yolo_weights && cd ~/ppe_runs/yolo_weights   # yolo11n.pt를 여기에 둠

학습과 test 평가 (저장소 루트에서, 결과는 `~/ppe_runs/yolo11n_v1/`):

    tools/ppe_training/train_yolo.sh

여기서 나오는 AP는 Ultralytics 계산값이라 `evaluate.py` 값과 그대로 비교하지 않습니다.

## 8. Pi 5 추론 시간·부하 측정

`pi_bench.py`는 장당 추론 시간만 재고, `bench_load.py`는 정해진 시간 동안 계속 돌리며 CPU·메모리·온도·클럭·과열 제한까지 잽니다. 두 스크립트, 가중치, `images/`(jpg)를 Pi의 한 폴더(`~/pi_bench`)에 넣고 그 폴더에서 실행합니다. Pi의 ROS 파이썬과 섞이지 않게 별도 가상환경을 씁니다. Pi에 `python3-venv`와 pip이 없어 pip을 따로 받습니다.

    python3 -m venv --without-pip ~/venvs/pibench
    curl -fsSL https://bootstrap.pypa.io/get-pip.py | ~/venvs/pibench/bin/python -
    ~/venvs/pibench/bin/pip install torch==2.11.0 torchvision==0.26.0 --index-url https://download.pytorch.org/whl/cpu
    ~/venvs/pibench/bin/pip install rfdetr==1.13.2 ultralytics==8.4.254 ncnn==1.0.20261020 psutil
    ~/venvs/pibench/bin/yolo settings sync=False

    cd ~/pi_bench && V=~/venvs/pibench/bin/python
    $V pi_bench.py --kind yolo --weights yolo11n_ncnn_model --images images
    $V bench_load.py --kind yolo --weights yolo11n_ncnn_model --seconds 120
    $V bench_load.py --kind yolo --weights yolo11n_ncnn_model --seconds 90 --fps 5   # 처리 속도 제한
    $V bench_load.py --kind rfdetr --weights rfdetr_s_v1.pth --seconds 90

모델은 하나씩 돌리고, 온도가 내려간 뒤(12-23에는 약 63~66 ℃) 다음 측정을 시작합니다. `throttled`가 `0`이 아니면 부팅 뒤 과열·전압 제한이 걸린 적이 있다는 뜻이고, 부팅 뒤 누적이라 이전 측정의 흔적도 남습니다. 12-23 결과는 [B 진행기록](../../docs/parts/B_영상인식_대상관리/작업계획_및_진행기록.md) 4장에 있습니다.

## 9. Pi 5에서 안전모·사람 모델 2개를 함께 측정

`bench_pair.py`는 프레임마다 두 NCNN 모델을 차례로 돌려 합친 시간과 fps·CPU·온도를 잽니다. 8절 가상환경에 `pnnx`를 더 설치하고, `~/pi_bench`에서 입력 크기별로 변환합니다. 학습한 모델과 COCO 사전학습 모델의 파일 이름이 둘 다 `yolo11n.pt`라서 `helmet.pt`(학습한 것)와 `person.pt`(COCO)로 바꿔 둡니다. 변환 폴더 이름은 `<이름>_<크기>_ncnn_model`이어야 합니다.

    cd ~/pi_bench && V=~/venvs/pibench/bin && $V/pip install pnnx==20261020
    cp yolo11n.pt helmet.pt
    curl -fL -o person.pt https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo11n.pt
    $V/python - <<'PY'
    import shutil
    from ultralytics import YOLO
    for name in ('helmet', 'person'):
        for tag, size in (('416', 416), ('320', 320), ('416x320', (320, 416))):   # 튜플은 (세로, 가로)
            out = YOLO(f'{name}.pt').export(format='ncnn', imgsz=size, device='cpu')
            shutil.move(out, f'{name}_{tag}_ncnn_model')
    PY

    $V/python bench_pair.py --size 416x320 --fps 5 --seconds 100   # 5 fps로 제한
    $V/python bench_pair.py --size 416x320 --seconds 12            # 제한 없음
    $V/python bench_pair.py --size 416x320 --boxes                 # 원본 사진에서 찾은 박스 수만

`--size`는 정사각형 숫자(`640`·`416`·`320`)와 `416x320`만 받습니다. ROS 카메라와 함께 잴 때는 다른 터미널에서 `ros2 launch raspbot_bringup real.launch.py mock:=true camera:=true`를 먼저 켭니다(모의 모드라 모터·서보는 움직이지 않음). 12-24 결과는 [B 진행기록](../../docs/parts/B_영상인식_대상관리/작업계획_및_진행기록.md) 4장에 있습니다.

## 10. 입력 크기별 정확도 비교 (RF-DETR·YOLO 같은 계산)

`predict_yolo.py`가 YOLO 예측을 COCO 결과 json으로 저장하고, `evaluate.py --predictions`가 RF-DETR과 같은 방법으로 채점합니다. RF-DETR은 5절에서 `--out`으로 저장한 예측을 그대로 씁니다. 저장소 밖 작업 폴더에서 학습한 `best.pt`를 `yolo11n.pt`로 복사한 뒤(`$REPO`는 저장소 경로):

    Y=~/venvs/yolo/bin/python
    $Y -c "from ultralytics import YOLO; YOLO('yolo11n.pt').export(format='ncnn', imgsz=[320, 416], device='cpu')"   # (세로, 가로)
    mv yolo11n_ncnn_model yolo11n_416x320_ncnn_model
    $Y $REPO/tools/ppe_training/predict_yolo.py --weights yolo11n_416x320_ncnn_model \
        --size 416x320 --data ~/datasets/ppe_b_v1 --out yolo11n_416x320.json
    ~/venvs/ppe-train/bin/python $REPO/tools/ppe_training/evaluate.py \
        --predictions yolo11n_416x320.json --data ~/datasets/ppe_b_v1

12-24 결과는 [B 진행기록](../../docs/parts/B_영상인식_대상관리/작업계획_및_진행기록.md) 4장에 있습니다.

## 11. Pi 안전모 모델 입력 640·416×320의 머리 크기별 비교

공개 자료 test를 640×480 화면에 맞춰 넣고 5단계로 줄여, 10절에서 만든 NCNN 모델 두 개(Pi에 넣은 것과
같은 파일)의 머리·안전모 재현율을 크기 구간별로 셉니다. 사람 검출과 시간 확정은 넣지 않은 참고값입니다.
PC CPU(12스레드)에서 약 13분 걸렸습니다.

```bash
V=~/venvs/yolo/bin/python
$V tools/ppe_training/size_compare.py --out ~/ppe_runs/size_1229
```

## 12. 카메라 1장의 검출기 원본 상자 보기 (`pi_peek.py`)

압축 카메라 토픽에서 1장을 메모리로만 받아(저장 없음) 사람·안전모 모델의 상자를 conf 0.1부터 출력합니다. 인식 노드와 같은 환경(ROS, 워크스페이스, YOLO 가상환경 `PYTHONPATH`)에서 실행하며, 416×320은 `--params-file`로 덮어쓸 설정을 줍니다.

    python3 pi_peek.py                                              # perception_pi.yaml 그대로 (안전모 640)
    python3 pi_peek.py --params-file ~/ppe_runs/pi/helmet416.yaml   # 안전모 416×320
