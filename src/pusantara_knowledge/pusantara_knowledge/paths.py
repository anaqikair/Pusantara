from pathlib import Path


def default_data_dir():
    """Find package data in a source checkout or an installed ROS package."""
    source_dir = Path(__file__).resolve().parent.parent / "data"
    if source_dir.is_dir():
        return source_dir

    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("pusantara_knowledge")) / "data"
    except Exception as exc:
        raise RuntimeError(
            "Cannot locate pusantara_knowledge data. Build and source the "
            "workspace, or pass --data-dir explicitly."
        ) from exc


def default_db_path():
    path = Path.home() / ".local" / "share" / "pusantara_knowledge"
    path.mkdir(parents=True, exist_ok=True)
    return path / "malaysia_knowledge.db"
