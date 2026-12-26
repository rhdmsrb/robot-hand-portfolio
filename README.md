# 로봇 핸드 포트폴리오

`index.html`을 브라우저로 열면 됩니다. 서버는 필요 없고, three.js와 글꼴을 CDN에서 받으므로 인터넷 연결은 필요합니다.

- `data/`: 상위 폴더의 URDF와 STL에서 만든 웹용 모델과 썸네일 (직접 고치지 않음)
- `data/profile.js`: 이름, 한 줄 소개, 링크. 채우면 화면 위쪽에 나옵니다
- `retarget.js`: 사람 손의 21개 점을 로봇 관절 각도로 바꾸는 계산 (감쇠 최소제곱법)
- `data/hand_landmarker.js`: MediaPipe 손 인식 모델 (Google, Apache 2.0). 카메라를 켤 때만 불러옵니다
- `vendor/mediapipe/`: MediaPipe 실행 파일 0.10.21 (Google, Apache 2.0). 웹서버에 올렸을 때 쓰고, 파일을 직접 열면 CDN에서 받습니다
- `build/check-retarget.cjs`: 예시 동작을 20종에 적용해 손끝 오차와 계산 시간을 출력
- `build/figs.mjs`: 설명용 이미지 `data/figs` 생성
- `build/convert.mjs`: URDF와 STL을 `data/*.js`로 변환
- `build/tune.json`: 손별 방향과 쥐기 자세 보정
- `build/thumbs.mjs`: 설치된 Chrome으로 썸네일 생성

다시 만들기: `cd build && npm install && npm run build && npm run thumbs`

iCloud 동기화 폴더에서는 STL을 다시 내려받느라 느릴 수 있습니다. 이때는 원본을 동기화되지 않는 폴더에 복사하고 `HANDS_SRC=<복사한 폴더>`를 지정하세요.
