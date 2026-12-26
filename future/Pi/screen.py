"""车载屏。只有在主线程完成显示刷新后才向主控返回 SHOWN。"""
import cv2
import numpy as np

WINDOW = "Gongxun 2027"


def render(settings, code, picked, placed, state):
    """按像素设置字高。实际毫米高度和遮挡需在车载屏上用尺检查。"""
    width, height = settings.getint("width"), settings.getint("height")
    canvas = np.zeros((height, width, 3), np.uint8)
    font = cv2.FONT_HERSHEY_SIMPLEX

    def line(text, center, pixels, color):
        thickness = max(2, pixels//14)
        scale = cv2.getFontScaleFromHeight(font, pixels, thickness)
        (w, h), _ = cv2.getTextSize(text, font, scale, thickness)
        if w + 16 > width or h * 1.4 > height/4:
            raise ValueError("车载屏分辨率不足以容纳指定字高")
        cv2.putText(canvas, text, ((width-w)//2, center+h//2), font, scale,
                    color, thickness, cv2.LINE_AA)

    labels = {"run": "RUN", "finish": "FINISH", "trial": "TEST ONLY", "idle": "READY"}
    if state.startswith("fault:"):
        line("FAULT " + state.split(":", 1)[1], height//8, min(36, height//10), (40, 40, 255))
    else:
        line(labels[state], height//8, min(36, height//10), (0, 180, 255))
    line(code, height*3//8, settings.getint("code_px"), (255, 255, 255))
    size = settings.getint("count_px")
    line("PICK   " + str(picked), height*5//8, size, (140, 255, 80))
    line("PLACE  " + str(placed), height*7//8, size, (140, 255, 80))
    return canvas


class Screen:
    def __init__(self, settings):
        self.settings = settings
        self.current = None
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, settings.getint("width"), settings.getint("height"))
        if settings.getboolean("fullscreen"):
            cv2.setWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
        self.show(("---+---+---+---", "0", "0", "idle"))

    def show(self, arguments):
        self.current = render(self.settings, *arguments)
        cv2.imshow(WINDOW, self.current)
        self.refresh()

    def refresh(self):
        key = cv2.waitKey(1)
        if key == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            raise RuntimeError("车载显示窗口已关闭")

    def close(self):
        cv2.destroyAllWindows()
