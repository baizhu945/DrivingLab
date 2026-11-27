"""Optional reduced-resolution 3D framebuffer. HUD and window keep their native size."""
import ctypes as C


FRAMEBUFFER = 0x8D40
RENDERBUFFER = 0x8D41
COLOR = 0x8CE0
DEPTH = 0x8D00


class SceneTarget:
    def __init__(self, sdl, scale):
        self.scale = scale
        self.fbo = C.c_uint()
        self.buffers = (C.c_uint * 2)()
        self.requested_size = None
        self.active = False
        if scale == 100:
            return
        i, u, p = C.c_int, C.c_uint, C.c_void_p
        api = {
            "GenFramebuffers": (None, i, p), "BindFramebuffer": (None, u, u),
            "DeleteFramebuffers": (None, i, p), "CheckFramebufferStatus": (u, u),
            "GenRenderbuffers": (None, i, p), "BindRenderbuffer": (None, u, u),
            "DeleteRenderbuffers": (None, i, p), "RenderbufferStorage": (None, u, u, i, i),
            "FramebufferRenderbuffer": (None, u, u, u, u),
            "BlitFramebuffer": (None, i, i, i, i, i, i, i, i, u, u),
        }
        for name, signature in api.items():
            address = (sdl.GL_GetProcAddress(("gl" + name).encode())
                       or sdl.GL_GetProcAddress(("gl" + name + "EXT").encode()))
            if not address:
                return
            setattr(self, name, C.CFUNCTYPE(*signature)(address))
        self.GenFramebuffers(1, C.byref(self.fbo))
        self.GenRenderbuffers(2, self.buffers)

    def begin(self, width, height):
        if not self.fbo.value:
            return width, height
        size = max(1, round(width*self.scale/100)), max(1, round(height*self.scale/100))
        if size != self.requested_size:
            self.requested_size = size
            self.BindFramebuffer(FRAMEBUFFER, self.fbo.value)
            for buffer, kind, attachment in zip(self.buffers, (0x8058, 0x81A6), (COLOR, DEPTH)):
                self.BindRenderbuffer(RENDERBUFFER, buffer)
                self.RenderbufferStorage(RENDERBUFFER, kind, *size)
                self.FramebufferRenderbuffer(FRAMEBUFFER, attachment, RENDERBUFFER, buffer)
            self.BindRenderbuffer(RENDERBUFFER, 0)
            self.active = self.CheckFramebufferStatus(FRAMEBUFFER) == 0x8CD5
            if not self.active:
                self.BindFramebuffer(FRAMEBUFFER, 0)
        self.bind()
        return size if self.active else (width, height)

    def bind(self):
        if self.active:
            self.BindFramebuffer(FRAMEBUFFER, self.fbo.value)

    def present(self, gl, width, height):
        if self.active:
            self.BindFramebuffer(0x8CA8, self.fbo.value)  # read from 3D frame
            self.BindFramebuffer(0x8CA9, 0)               # draw to window
            self.BlitFramebuffer(0, 0, *self.requested_size, 0, 0, width, height, 0x4000, 0x2601)
            self.BindFramebuffer(FRAMEBUFFER, 0)
            gl.Viewport(0, 0, width, height)

    def close(self):
        if self.fbo.value:
            self.DeleteRenderbuffers(2, self.buffers)
            self.DeleteFramebuffers(1, C.byref(self.fbo))
