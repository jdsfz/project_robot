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
