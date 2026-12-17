import ctypes as C
from ctypes import c_void_p as P,c_ulong as W,c_uint as U,byref
from PyQt5.QtWidgets import QApplication
from PyQt5.QtGui import QGuiApplication
app=QApplication([])
x=C.CDLL("libX11.so.6")
x.XOpenDisplay.argtypes=[C.c_char_p]; x.XOpenDisplay.restype=P
x.XDefaultRootWindow.argtypes=[P]; x.XDefaultRootWindow.restype=W
x.XQueryTree.argtypes=[P,W,C.POINTER(W),C.POINTER(W),C.POINTER(C.POINTER(W)),C.POINTER(U)]
x.XFetchName.argtypes=[P,W,C.POINTER(C.c_char_p)]
x.XFree.argtypes=[P]
d=x.XOpenDisplay(None)
def walk(w):
    name=C.c_char_p()
    if x.XFetchName(d,w,byref(name)) and name.value:
        title=name.value.decode(errors="replace")
        x.XFree(name)
        if "SET-POSE-111" in title and "RViz" in title:
            pix=QGuiApplication.primaryScreen().grabWindow(w)
            if pix.isNull() or not pix.save("/view/localisation/cbs-rviz.png"): raise RuntimeError("Window capture failed")
            print(title,pix.size())
            return True
    a,b,num=W(),W(),U()
    kids=C.POINTER(W)()
    if x.XQueryTree(d,w,byref(a),byref(b),byref(kids),byref(num)):
        children=list(kids[:num.value])
        if kids: x.XFree(kids)
        return any(walk(k) for k in children)
    return False
if not walk(x.XDefaultRootWindow(d)): raise RuntimeError("RViz window not found")

