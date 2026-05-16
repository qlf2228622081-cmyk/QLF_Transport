#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
相机内参标定脚本
================

从 Calibrate_Images 目录读取棋盘格图片，计算相机内参和畸变系数，
并保存到 camera_calibration.npz，供运行时畸变矫正使用。
"""

from pathlib import Path
import sys

import cv2
import numpy as np

from config import CalibrationConfig


def collect_calibration_images(image_dir, extensions):
    image_path = Path(image_dir)
    if not image_path.exists():
        raise FileNotFoundError(f"标定图片目录不存在: {image_path}")

    images = [
        path for path in image_path.iterdir()
        if path.is_file() and path.suffix.lower() in extensions
    ]
    return sorted(images)


def build_object_points(chessboard_size, square_size_mm):
    objp = np.zeros((np.prod(chessboard_size), 3), np.float32)
    objp[:, :2] = np.indices(chessboard_size).T.reshape(-1, 2)
    objp *= float(square_size_mm)
    return objp


def find_corners(image_paths, chessboard_size, square_size_mm):
    objp = build_object_points(chessboard_size, square_size_mm)
    objpoints = []
    imgpoints = []
    valid_image_paths = []
    image_size = None

    criteria = (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        30,
        0.001,
    )
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE

    for path in image_paths:
        img = cv2.imread(str(path))
        if img is None:
            print(f"[跳过] 无法读取图片: {path}")
            continue

        current_size = (img.shape[1], img.shape[0])
        if image_size is None:
            image_size = current_size
        elif current_size != image_size:
            print(f"[跳过] 分辨率不一致: {path} {current_size}, 期望 {image_size}")
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, chessboard_size, flags)
        if not found:
            print(f"[无角点] {path}")
            continue

        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        objpoints.append(objp.copy())
        imgpoints.append(corners2)
        valid_image_paths.append(path)
        print(f"[有效] {path}")

    return objpoints, imgpoints, valid_image_paths, image_size


def calculate_reprojection_errors(objpoints, imgpoints, rvecs, tvecs, camera_matrix, dist_coeffs):
    errors = []
    for objp, imgp, rvec, tvec in zip(objpoints, imgpoints, rvecs, tvecs):
        projected, _ = cv2.projectPoints(objp, rvec, tvec, camera_matrix, dist_coeffs)
        error = cv2.norm(imgp, projected, cv2.NORM_L2) / len(projected)
        errors.append(float(error))
    return errors


def save_calibration(output_file, camera_matrix, dist_coeffs, image_size, errors, rms_error):
    output_path = Path(output_file)
    np.savez(
        str(output_path),
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs,
        image_size=np.array(image_size, dtype=np.int32),
        chessboard_size=np.array(CalibrationConfig.CHESSBOARD_SIZE, dtype=np.int32),
        square_size_mm=np.array(CalibrationConfig.SQUARE_SIZE_MM, dtype=np.float32),
        reprojection_errors=np.array(errors, dtype=np.float32),
        mean_reprojection_error=np.array(float(np.mean(errors)), dtype=np.float32),
        max_reprojection_error=np.array(float(np.max(errors)), dtype=np.float32),
        rms_error=np.array(float(rms_error), dtype=np.float32),
    )
    return output_path


def main():
    try:
        images = collect_calibration_images(
            CalibrationConfig.IMAGE_DIR,
            CalibrationConfig.IMAGE_EXTENSIONS,
        )
    except FileNotFoundError as exc:
        print(f"[错误] {exc}")
        return 1

    if not images:
        print(f"[错误] 没有标定图片: {CalibrationConfig.IMAGE_DIR}")
        print(f"请放入 {CalibrationConfig.IMAGE_EXTENSIONS} 格式的棋盘格图片后重试。")
        return 1

    print(f"[开始] 找到 {len(images)} 张候选标定图片")
    objpoints, imgpoints, valid_paths, image_size = find_corners(
        images,
        CalibrationConfig.CHESSBOARD_SIZE,
        CalibrationConfig.SQUARE_SIZE_MM,
    )

    valid_count = len(valid_paths)
    if valid_count < CalibrationConfig.MIN_VALID_IMAGES:
        print(
            f"[错误] 有效标定图片不足: {valid_count}/"
            f"{CalibrationConfig.MIN_VALID_IMAGES}"
        )
        return 1

    if image_size is None:
        print("[错误] 未能确定标定图片分辨率")
        return 1

    rms_error, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        objpoints,
        imgpoints,
        image_size,
        None,
        None,
    )

    errors = calculate_reprojection_errors(
        objpoints,
        imgpoints,
        rvecs,
        tvecs,
        camera_matrix,
        dist_coeffs,
    )
    mean_error = float(np.mean(errors))
    max_error = float(np.max(errors))

    print("相机内参矩阵 camera_matrix:")
    print(camera_matrix)
    print("畸变系数 dist_coeffs:")
    print(dist_coeffs)
    print(f"OpenCV RMS 重投影误差: {rms_error:.4f}")
    print(f"平均重投影误差: {mean_error:.4f}, 最大: {max_error:.4f}")

    for path, error in zip(valid_paths, errors):
        print(f"[误差] {path.name}: {error:.4f}")

    if max_error > CalibrationConfig.MAX_REPROJECTION_ERROR:
        print(
            f"[警告] 最大重投影误差 {max_error:.4f} 超过配置阈值 "
            f"{CalibrationConfig.MAX_REPROJECTION_ERROR:.4f}"
        )

    output_path = save_calibration(
        CalibrationConfig.OUTPUT_FILE,
        camera_matrix,
        dist_coeffs,
        image_size,
        errors,
        rms_error,
    )
    print(f"[完成] 标定参数已保存: {output_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
