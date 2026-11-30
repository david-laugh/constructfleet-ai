"""16가지 전처리 (팀장님 목록). 입력/출력 BGR uint8 (1채널 결과는 3채널로 복제)."""
import cv2
import numpy as np


def _gamma(img, g):
    lut = np.array([((i / 255.0) ** g) * 255 for i in range(256)], np.uint8)
    return cv2.LUT(img, lut)


def _gray3(g):
    return cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)


def original(img): return img
def grayscale(img): return _gray3(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
def gamma_bright(img): return _gamma(img, 0.6)
def gamma_dark(img): return _gamma(img, 1.6)


def clahe(img):
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
    lab[..., 0] = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(lab[..., 0])
    return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)


def hist_eq(img):
    ycc = cv2.cvtColor(img, cv2.COLOR_BGR2YCrCb)
    ycc[..., 0] = cv2.equalizeHist(ycc[..., 0])
    return cv2.cvtColor(ycc, cv2.COLOR_YCrCb2BGR)


def brightness(img): return cv2.convertScaleAbs(img, alpha=1.0, beta=40)
def contrast(img): return cv2.convertScaleAbs(img, alpha=1.5, beta=-0.5 * 128 + 0)


def white_balance(img):  # gray world
    f = img.astype(np.float32)
    m = f.reshape(-1, 3).mean(0)
    return np.clip(f * (m.mean() / np.maximum(m, 1)), 0, 255).astype(np.uint8)


def gaussian_blur(img): return cv2.GaussianBlur(img, (5, 5), 0)
def median_blur(img): return cv2.medianBlur(img, 5)
def bilateral(img): return cv2.bilateralFilter(img, 9, 75, 75)


def unsharp(img):
    b = cv2.GaussianBlur(img, (0, 0), 3)
    return cv2.addWeighted(img, 1.5, b, -0.5, 0)


def nl_means(img): return cv2.fastNlMeansDenoisingColored(img, None, 7, 7, 7, 21)


def sobel(img):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    m = cv2.magnitude(cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3))
    return _gray3(cv2.normalize(m, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8))


def canny(img):
    g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (3, 3), 0)
    return _gray3(cv2.Canny(g, 50, 150))


METHODS = {
    "Original": original, "Grayscale": grayscale, "Gamma Bright": gamma_bright, "Gamma Dark": gamma_dark,
    "CLAHE": clahe, "Histogram Equalization": hist_eq, "Brightness Adjustment": brightness,
    "Contrast Enhancement": contrast, "White Balance": white_balance, "Gaussian Blur": gaussian_blur,
    "Median Blur": median_blur, "Bilateral Filter": bilateral, "Unsharp Mask": unsharp,
    "Non-local Means Denoising": nl_means, "Sobel Edge": sobel, "Canny Edge": canny,
}
PARAMS = {
    "Gamma Bright": "gamma 0.6", "Gamma Dark": "gamma 1.6", "CLAHE": "LAB L, clip 2.0, tile 8x8",
    "Histogram Equalization": "YCrCb Y", "Brightness Adjustment": "+40", "Contrast Enhancement": "x1.5, -64",
    "White Balance": "gray world", "Gaussian Blur": "5x5", "Median Blur": "5", "Bilateral Filter": "d9, 75, 75",
    "Unsharp Mask": "sigma 3, 1.5/-0.5", "Non-local Means Denoising": "h 7", "Sobel Edge": "3x3 magnitude",
    "Canny Edge": "50/150",
}
