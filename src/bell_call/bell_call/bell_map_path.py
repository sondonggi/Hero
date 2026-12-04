"""호기별 호출벨 매핑 파일 위치.

벨 ID 는 호기마다 달라 git 으로 공유하면 pull 때 다른 호기 설정을 덮어쓴다.
그래서 실제 매핑은 저장소 밖 ~/.hero/bell_map.yaml 에 두고, 패키지의
config/bell_map.yaml 은 그 파일이 없을 때 한 번 복사해 오는 초기값으로만 쓴다.
"""

import os
import shutil

from ament_index_python.packages import get_package_share_directory


def local_bell_map_path() -> str:
    env_path = os.environ.get("HERO_BELL_MAP")
    if env_path:
        return env_path
    return os.path.join(os.path.expanduser("~"), ".hero", "bell_map.yaml")


def seed_bell_map_path() -> str:
    try:
        share = get_package_share_directory("bell_call")
    except Exception:
        return ""
    return os.path.join(share, "config", "bell_map.yaml")


def ensure_local_bell_map() -> str:
    path = local_bell_map_path()
    if not os.path.exists(path):
        seed = seed_bell_map_path()
        if seed and os.path.isfile(seed):
            try:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                shutil.copyfile(seed, path)
            except OSError:
                # 복사를 못 해도 launch 가 죽지 않고 초기값으로라도 운행한다.
                return seed
    return path
