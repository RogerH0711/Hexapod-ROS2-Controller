# variables define
#----------------------------------------------------------------------------------------------------
W = 640
H = 360
BLUE_THRESH = dict(h=(100, 130), s=(120, 255), v=(70, 255))   # 暫定 ??這一坨看不懂 好像是測試用的
MIN_PIXELS = 9
MAX_RETRY = 1
DMA_TIMEOUT_S = 0.100  
DONE_TIMEOUT_S = 0.010
EXPECTED_FCLK_MHZ = 100
HSV_H_THRESH, HSV_S_THRESH, HSV_V_THRESH = 0x0C, 0x10,0x14
CTRL_REG = 0x00
STATUS_REG = 0x04
RES_REGS = dict(PIXEL_COUNT=0x18, SUM_X=0x1C, SUM_Y=0x20,
                BBOX_XMIN=0x24, BBOX_XMAX=0x28, BBOX_YMIN=0x2C, BBOX_YMAX=0x30, FOUND=0x34)

MM2S_DMASR = 0x04
DMASR_ERR_MASK = (1 << 4) | (1 << 5) | (1 << 6)
DMASR_IOC = 1 << 12
#----------------------------------------------------------------------------------------------------
#報錯訊息
class PLError(Exception):
    """PL 硬體讀寫或狀態異常"""
    pass
class PLTimeout(RuntimeError): pass
#----------------------------------------------------------------------------------------------------
# 接收 && 實作除法
#----------------------------------------------------------------------------------------------------
import numpy as np
from dataclasses import dataclass, field
from typing import Optional
import time
@dataclass
class FrameResult:
    found : bool
    n : int 
    sum_x : int
    sum_y : int
    xmin : int
    xmax : int
    ymin : int
    ymax : int
    cx : Optional[int] = None
    cy : Optional[int] = None
    has_target : bool = False
    retries: int = 0
    timing: dict = field(default_factory=dict)

    # 打包 把散的放在一起 方便後面畫圖 畫框和比對習慣的順序
    @property
    def bbox(self):
        return (self.xmin, self.ymin, self.xmax, self.ymax)

def make_result(found, n, sum_x, sum_y, xmin, xmax, ymin, ymax):
    has = bool(found) and n >= MIN_PIXELS
    cx = sum_x // n if has else None
    cy = sum_y // n if has else None
    return FrameResult(bool(found), n, sum_x, sum_y, xmin, xmax, ymin, ymax, cx, cy, has)
#----------------------------------------------------------------------------------------------------

#----------------------------------------------------------------------------------------------------
#配置記憶體 

class VisionCore:
    def __init__(self, mmio, dma, alloc, h = H, w = W, thresh = None):
        self.mmio, self.dma = mmio, dma
        self.w, self.h = w, h
        self.buf = alloc(shape = (h, w, 4), dtype = np.uint8)
        self.buf[:] = 0
        self.thresh = thresh or BLUE_THRESH
        self.init_hw()

    @classmethod
    def from_overlay(cls, bitfile ="hexavision.bit", **kw): #名稱不對改這
        from pynq import Overlay, allocate, Clocks # type: ignore
        ol = Overlay(bitfile)
        print(f"載入後 FCLK0 = {Clocks.fclk0_mhz} MHz")       # 改之前先看一眼，預期 62.5
        Clocks.fclk0_mhz = EXPECTED_FCLK_MHZ                  # 拉回設計值
        mhz = Clocks.fclk0_mhz
        print(f"設定後 FCLK0 = {mhz} MHz")
        print("IP:", list(ol.ip_dict.keys()))
        if abs(mhz - EXPECTED_FCLK_MHZ) > 1:
            raise PLError(f"FCLK0 是 {mhz} MHz，不是 {EXPECTED_FCLK_MHZ}")
        return cls(ol.vision_core_0, ol.axi_dma_0, allocate, **kw) 
        # 觸發initialize __init__

    #initialize reset and frame_done

    def soft_reset(self):
        self.mmio.write(CTRL_REG, 0)
        self.mmio.write(CTRL_REG, 1)

    def clear_done(self):
        self.mmio.write(STATUS_REG, 1)

    def init_hw(self):
        self.soft_reset()
        self.set_thresholds(**self.thresh)
        self.clear_done()
    # 閾值設定和暫存器寫入測試

    def set_thresholds(self, h, s, v):
        for name, (lo, hi), reg in (("h", h, HSV_H_THRESH), ("s", s, HSV_S_THRESH), ("v", v, HSV_V_THRESH)):
            if not (0 <= lo <= hi <= 255):
                raise ValueError(f"{name} 閾值不合法: {lo}, {hi}")
            self.mmio.write(reg, lo | hi << 8)
            back = self.mmio.read(reg) & 0xFFFF
            if(back != (lo | hi << 8)):
                raise PLError(f"閾值 {name} 讀回 {back:#06x} 與寫入不符")
        self.thresh = dict(h=h, s=s, v=v)
#----------------------------------------------------------------------------------------------------
#時間延遲 偵測完成旗標(MM2S) frame_done(S2MM) 

    def _wait_dma(self):
        t0 = time.perf_counter()
        while True:
            sr = self.dma.mmio.read(MM2S_DMASR)
            if sr & DMASR_ERR_MASK:
                raise PLTimeout(f"DMA 錯誤 DMASR={sr:#010x}")
            if sr & DMASR_IOC:
                self.dma.mmio.write(MM2S_DMASR, DMASR_IOC)   # 清完成旗標
                return
            if time.perf_counter() - t0 > DMA_TIMEOUT_S:
                raise PLTimeout(f"DMA 傳送逾時 DMASR={sr:#010x}（常見：TLAST、位寬、位址）")



    def _wait_done(self):
        t0 = time.perf_counter()
        while not(self.mmio.read(STATUS_REG) & 1):
            if time.perf_counter() - t0 > DONE_TIMEOUT_S:
                raise PLTimeout("frame_done 超過 10 ms 沒拉起")



    def _read_results(self):
        v = {k: self.mmio.read(off) for k, off in RES_REGS.items()}
        return make_result(v["FOUND"] & 1, v["PIXEL_COUNT"], v["SUM_X"], v["SUM_Y"],
                    v["BBOX_XMIN"], v["BBOX_XMAX"], v["BBOX_YMIN"], v["BBOX_YMAX"])

#----------------------------------------------------------------------------------------------------
    # 處理一張圖 防止偵測出錯
    def process(self, frame):
            """送一張 BGR (h, w, 3) uint8 的圖，回傳 FrameResult。"""
            last = None
            for attempt in range(MAX_RETRY +1):
                try:
                    r = self._process_once(frame)
                    r.retries = attempt
                    return r
                except PLTimeout as e:
                    last = e
                    print(f"[pl_driver] 第 {attempt + 1} 次失敗：{e}；soft reset 後重送")
                    self.recover()
            raise PLError(f"重送 {MAX_RETRY} 次仍失敗：{last}")
    
    def _process_once(self, frame):
        if frame.shape != (self.h, self.w, 3):
            raise ValueError(f"frame 尺寸 {frame.shape} != {(self.h, self.w, 3)}")
        pc = time.perf_counter
        a = pc()
        self.buf[:, :, :3] = frame
        self.buf.flush()
        b = pc() 
        self.clear_done()
        self.dma.mmio.write(MM2S_DMASR, DMASR_IOC)
        c = pc()
        self.dma.sendchannel.transfer(self.buf)
        self._wait_dma()
        d = pc()
        self._wait_done()
        e = pc()
        r = self._read_results()
        f = pc()
        r.timing = dict(fill=b - a, ctrl=c - b, dma=d - c,
                        wait_done=e - d, read=f - e, total=f - a)
        return r

    def recover(self):
        try:
            self.dma.sendchannel.stop()
        except Exception:
            pass
        self.soft_reset()
        self.clear_done()


    def dump_status(self):
        print(f"CTRL={self.mmio.read(CTRL_REG):#x}  STATUS={self.mmio.read(STATUS_REG):#x}")
        for k, off in RES_REGS.items():
            print(f"  {k} = {self.mmio.read(off)}")

def check_passthrough(r, w = W, h = H):
    expected = dict(n=w*h, sum_x=h*w*(w-1)//2, sum_y=w*h*(h-1)//2,
                xmin=0, xmax=w-1, ymin=0, ymax=h-1, found=True,
                cx=319, cy=179)
    bad = [f"{k}: 讀到 {getattr(r,k)}，應為 {v}" for k, v in expected.items()
        if getattr(r, k) != v]
    return (not bad), bad