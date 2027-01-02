"""
aruco_evaluator.py
================================================================================
역할:
    ROS 2 통신 코드와 분리된 "순수 ArUco 판독 및 우선순위 판정 모듈"입니다.
    이렇게 로직을 따로 분리해 두면 로봇이나 ROS 2 토픽을 띄우지 않고도
    pytest로 모든 예외 케이스를 빠르게 단위 테스트할 수 있습니다.

플로우차트 대응 (ArUco_플로우차트_v2.png):
    - C3-1: 내부 상태 초기화 -> 다음 shot/roi 꺼내기 -> 디코딩·Grayscale -> ArUco 마커 검출 -> 목표 ID 1순위 판정(Early Exit)
    - C3-2: 추종 대상 타/탈락 ID 기록 -> 반복(연결자 R) -> 최종 OTHER_ID / NOT_FOUND 결정

확정 규격:
    - ArUco 사전: DICT_4X4_50
    - 입력 이미지: 원본 픽셀 그대로 Crop된 JPEG q95 바이트 (추가 Crop 없음)
    - 상태 상수  : TARGET_FOUND = 1 / OTHER_ID = 2 / NOT_FOUND = 3
================================================================================
"""

from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Set

import cv2
import numpy as np

# ------------------------------------------------------------------------------
# 판정 상태 상수 (ant_interfaces/msg/ArucoResult.msg와 동일한 값)
# ROS 2 메시지 import 없이도 단위 테스트에서 사용할 수 있게 상수로도 둡니다.
# ------------------------------------------------------------------------------
TARGET_FOUND = 1  # 목표 작업자 ID가 어느 ROI에서든 1번이라도 검출됨 (최우선 · Early Exit)
OTHER_ID = 2      # 추종 대상(is_target_person=True) ROI에서 타 ID 또는 탈락 ID 검출됨
NOT_FOUND = 3     # 모든 shot × ROI 검사 후 목표 ID 및 추종 대상 타/탈락 ID 미검출


@dataclass
class EvaluationResult:
    """
    evaluate_shots() 함수가 돌려주는 판독 결과 데이터 클래스입니다.

    속성:
        status        : 최종 판정 상태 (TARGET_FOUND=1 / OTHER_ID=2 / NOT_FOUND=3)
        read_ids      : is_target_person=True ROI에서 읽힌 유효 ID (+ Early Exit 시 target_marker_id)
                        중복 제거 + 오름차순 정렬
        matched_count : 목표 ID 일치 여부 (TARGET_FOUND면 1, 실패면 0)
        inspected_rois: 실제 검사를 시도한 ROI 개수 (Early Exit 동작 확인·디버깅용)
        bystander_ids : 옆 사람(is_target_person=False) ROI에서 읽힌 타 ID (응답 제외, 로컬 로그 전용)
    """
    status: int
    read_ids: List[int] = field(default_factory=list)
    matched_count: int = 0
    inspected_rois: int = 0
    bystander_ids: List[int] = field(default_factory=list)


class ArucoRoiEvaluator:
    """
    DICT_4X4_50 사전을 이용해 여러 장(shots) × 여러 개(rois)의 JPEG 바이트 이미지를
    순차 판독하고 우선순위 규칙에 따라 최종 상태를 결정하는 클래스입니다.
    """

    def __init__(
        self,
        dict_id: int = cv2.aruco.DICT_4X4_50,
        min_marker_px: float = 20.0,
    ) -> None:
        """
        ArUco 사전과 검출기(ArucoDetector)를 노드 시작 시 1회만 생성해 재사용합니다.
        매 프레임 검출기를 새로 만들지 않아 불필요한 연산을 줄일 수 있습니다.

        인자:
            dict_id      : OpenCV ArUco 사전 (확정 규격: DICT_4X4_50)
            min_marker_px: 최소 마커 한 변 평균 픽셀 크기 (이 값 미만은 노이즈 오인식으로 무시)
                           실측 근거: 2차 360° 기준 1.0 m 평균 64.2 px, 2.0 m 평균 30.6 px,
                           1차 노이즈 오인식 6.7 px(ID=24)
        """
        self.min_marker_px = float(min_marker_px)

        # OpenCV ArUco 사전 로드 (확정 규격: DICT_4X4_50)
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)

        # 기본 검출 파라미터 생성
        # 필요 시 실물 테스트에서 adaptiveThresh/cornerRefinement 등을 여기서 튜닝합니다.
        self.detector_params = cv2.aruco.DetectorParameters()

        # OpenCV 4.7 이상에서는 ArucoDetector 객체 사용이 표준입니다.
        # (현재 환경: OpenCV 4.9.0)
        self.use_new_api = hasattr(cv2.aruco, "ArucoDetector")
        if self.use_new_api:
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.detector_params)
        else:
            self.detector = None

    def decode_to_gray(self, jpeg_bytes: Sequence[int]) -> Optional[np.ndarray]:
        """
        JPEG q95 압축 바이트 데이터를 OpenCV 흑백(Grayscale) 이미지 배열로 디코딩합니다.

        인자:
            jpeg_bytes: sensor_msgs/CompressedImage.data (bytes, bytearray 또는 uint8 배열)
        반환:
            성공 시 2차원 uint8 흑백 이미지(numpy.ndarray),
            빈 데이터이거나 깨진 JPEG여서 실패하면 None 반환
        """
        # 빈 데이터는 즉시 실패 처리
        if jpeg_bytes is None or len(jpeg_bytes) == 0:
            return None

        try:
            # 바이트 데이터를 1차원 uint8 NumPy 배열로 감싼 뒤 바로 흑백으로 디코딩합니다.
            # IMREAD_GRAYSCALE로 풀면 컬러 디코딩 -> 흑백 변환을 두 번 하지 않아도 되어 빠릅니다.
            np_arr = np.frombuffer(bytes(jpeg_bytes), dtype=np.uint8)
            gray = cv2.imdecode(np_arr, cv2.IMREAD_GRAYSCALE)
            return gray
        except Exception:
            # 예기치 않은 버퍼/디코딩 오류가 나더라도 전체 노드가 죽지 않게 None 반환
            return None

    def detect_ids(self, gray_image: np.ndarray) -> List[int]:
        """
        흑백 ROI 이미지 1장에서 ArUco 마커를 검출하고,
        최소 픽셀 크기(min_marker_px) 이상인 유효 마커 ID 리스트만 반환합니다.
        ※ 이미 김용수님 쪽에서 원본 픽셀 기준으로 잘라 보내주므로 추가 Crop은 하지 않습니다.
        """
        if self.use_new_api:
            # OpenCV 4.7+ API: (corners, ids, _rejected)
            corners, ids, _ = self.detector.detectMarkers(gray_image)
        else:
            # 구버전 OpenCV 호환 API
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray_image,
                self.aruco_dict,
                parameters=self.detector_params,
            )

        # 검출된 마커가 없으면 ids는 None이므로 빈 리스트 반환
        if ids is None or len(ids) == 0:
            return []

        # 초소형 노이즈 오인식(예: 6.7px ID=24)을 거르기 위한 최소 픽셀 크기 필터
        valid_ids: List[int] = []
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            pts = marker_corners.reshape((4, 2))
            w_px = float(np.linalg.norm(pts[1] - pts[0]))
            h_px = float(np.linalg.norm(pts[2] - pts[1]))
            avg_px = (w_px + h_px) / 2.0
            if avg_px >= self.min_marker_px:
                valid_ids.append(int(marker_id))

        return valid_ids

    def evaluate_shots(
        self,
        shots: Sequence,
        target_marker_id: int,
        rejected_marker_ids: Sequence[int] = (),
        warn_fn: Optional[Callable[[str], None]] = None,
    ) -> EvaluationResult:
        """
        5장 × 다중 ROI 묶음을 순서대로 검사해 최종 판정 결과를 반환합니다.

        중요 규칙:
            1) 이 함수가 호출될 때마다 내부 상태(read_ids, bystander_ids, other_id_found, matched_count)를
               새 지역 변수로 초기화합니다. (이전 요청 결과가 절대 섞이지 않음!)
            2) target_marker_id가 어느 사진·어느 ROI에서든 1번이라도 검출되면
               나머지 shot/roi를 보지 않고 즉시 TARGET_FOUND(1)를 반환합니다. (Early Exit)
            3) target_marker_id가 끝까지 나오지 않고,
               is_target_person == True 인 ROI에서 타 ID 또는 rejected_marker_ids가
               읽혔다면 OTHER_ID(2)를 반환합니다.
            4) is_target_person == False (옆 사람) ROI의 타 ID는 탈락 사유로 보지 않고,
               read_ids에서도 제외한 뒤 bystander_ids(로컬 로그 전용)로만 분리합니다.
            5) 위 조건에 모두 해당하지 않거나 shots/rois가 비어 있으면 NOT_FOUND(3)를 반환합니다.

        인자:
            shots              : .rois 속성을 가진 shot 객체 시퀀스 (예: ArucoShotArray.shots)
                                 각 roi는 .image.data, .is_target_person 속성을 가집니다.
            target_marker_id   : 찾아야 하는 목표 작업자 마커 ID
            rejected_marker_ids: 이미 탈락한 마커 ID 목록
            warn_fn            : 디코딩 실패 시 경고를 남길 콜백(예: node.get_logger().warning)
        """
        # ------------------------------------------------------------------
        # [C3-1] 내부 상태 초기화 (새 aruco/shots 요청마다 반드시 리셋)
        # ------------------------------------------------------------------
        read_ids: Set[int] = set()          # 응답에 포함할 ID (추종 대상 ROI 유효 ID + Early Exit target_id)
        bystander_ids: Set[int] = set()     # 옆 사람 ROI 타 ID (응답 제외, 로컬 로그 전용)
        other_id_found: bool = False        # 추종 대상 ROI에서 타/탈락 ID 발견 여부
        matched_count: int = 0              # 목표 ID 일치 횟수 (성공 시 1, 실패 시 0)
        inspected_rois: int = 0             # 실제 검사한 ROI 수 (Early Exit 검증용)

        # 빠른 포함 검사를 위해 탈락 ID 목록을 set으로 변환
        rejected_set: Set[int] = {int(mid) for mid in rejected_marker_ids}
        target_id = int(target_marker_id)

        # ------------------------------------------------------------------
        # [C3-1~C3-2] 이중 루프: 5장(shots) × 장마다 모든 각반(rois) 검사
        # 플로우차트의 검은 원 연결자 'R'이 바로 이 반복문의 다음 회차입니다.
        # ------------------------------------------------------------------
        for shot_idx, shot in enumerate(shots):
            for roi_idx, roi in enumerate(shot.rois):
                inspected_rois += 1

                # (1) JPEG q95 바이트 -> Grayscale 이미지 디코딩 (원본 픽셀 그대로)
                gray = self.decode_to_gray(roi.image.data)
                if gray is None:
                    # 개별 ROI가 깨져 있어도 전체 콜백을 중단하지 않고 해당 ROI만 건너뜁니다.
                    if warn_fn is not None:
                        warn_fn(
                            f"ROI 이미지 디코딩 실패: shot[{shot_idx}].roi[{roi_idx}] 건너뜀"
                        )
                    continue

                # (2) DICT_4X4_50 ArUco 마커 ID 검출
                detected_ids = self.detect_ids(gray)

                is_target = bool(roi.is_target_person)
                if is_target:
                    # 추종 대상 ROI: 유효 ID를 모두 read_ids에 기록
                    read_ids.update(detected_ids)
                else:
                    # 옆 사람 ROI: target_marker_id가 읽혀 Early Exit되는 경우에만
                    # target_id를 read_ids에 넣고, 그 외 타 ID는 bystander_ids(로그 전용)로 분리
                    if target_id in detected_ids:
                        read_ids.add(target_id)
                        bystander_ids.update(mid for mid in detected_ids if mid != target_id)
                    else:
                        bystander_ids.update(detected_ids)

                # (3) 1순위 판정: 목표 ID가 1번이라도 검출됐는가? (is_target_person 무관)
                if target_id in detected_ids:
                    matched_count = 1
                    # Early Exit: 나머지 shot/roi는 더 이상 검사하지 않고 즉시 성공 반환!
                    return EvaluationResult(
                        status=TARGET_FOUND,
                        read_ids=sorted(read_ids),
                        matched_count=matched_count,
                        inspected_rois=inspected_rois,
                        bystander_ids=sorted(bystander_ids),
                    )

                # (4) 2순위 판정: 추종 대상 ROI(is_target_person == True)에서
                #     다른 작업자 ID 또는 이미 탈락한 ID가 읽혔는가?
                if is_target and len(detected_ids) > 0:
                    has_other_or_rejected = any(
                        (mid != target_id) or (mid in rejected_set)
                        for mid in detected_ids
                    )
                    if has_other_or_rejected:
                        # 바로 종료하지 않고 끝까지 검사합니다!
                        # 이후 사진에서 target_marker_id가 나오면 TARGET_FOUND(1)가 우선하기 때문입니다.
                        other_id_found = True

                # ※ is_target_person == False(옆 사람) ROI의 타 ID는 위 if문을 통과하지 않으므로
                #    other_id_found를 True로 바꾸지 않고 read_ids에서도 제외됩니다.

        # ------------------------------------------------------------------
        # [C3-2] 모든 shot × ROI 검사 완료 후 최종 실패 유형 결정
        # ------------------------------------------------------------------
        final_status = OTHER_ID if other_id_found else NOT_FOUND

        return EvaluationResult(
            status=final_status,
            read_ids=sorted(read_ids),  # 중복 제거 + 오름차순 정렬
            matched_count=0,
            inspected_rois=inspected_rois,
            bystander_ids=sorted(bystander_ids),
        )
