/* Submit the sorted visible ranges without crossing the Python/driver
 * boundary for every texture, uniform and draw. Entry points belong to the
 * current SDL context. No driver or GL loader is linked into the module. */
#include <stddef.h>
#include <stdint.h>

enum {
    TRIANGLES = 0x0004, UNSIGNED_INT = 0x1405, TEXTURE_2D = 0x0de1,
    ALPHA_TEST = 0x0bc0, GREATER = 0x0204, BLEND = 0x0be2,
    SRC_ALPHA = 0x0302, ONE_MINUS_SRC_ALPHA = 0x0303
};

struct draw_api {
    void (*enable)(unsigned);
    void (*disable)(unsigned);
    void (*depth_mask)(unsigned char);
    void (*blend_func)(unsigned, unsigned);
    void (*bind_texture)(unsigned, unsigned);
    void (*alpha_func)(unsigned, float);
    void (*uniform1f)(int, float);
    void (*uniform3f)(int, float, float, float);
    void (*uniform4f)(int, float, float, float, float);
    void (*multi_draw)(unsigned, const int *, unsigned, const void *const *, int);
    int use_texture, response, emissive;
};

struct material {
    unsigned texture;
    int alpha_test, blend;
    float alpha_ref;
    float ambient, diffuse, specular, shininess;
    float emissive[3];
};

#ifdef _WIN32
__declspec(dllexport)
#endif
void dl_draw_track(const struct draw_api *gl, const struct material *materials,
                   const int32_t *ids, const int *counts, const void *const *offsets,
                   size_t length, int lit) {
    int blend = -1, textured = -1, alpha = -1;
    for (size_t start = 0; start < length;) {
        size_t end = start + 1;
        while (end < length && ids[end] == ids[start])
            ++end;
        const struct material *m = materials + ids[start];
        if (blend != m->blend) {
            blend = m->blend;
            if (blend) {
                gl->enable(BLEND);
                gl->blend_func(SRC_ALPHA, ONE_MINUS_SRC_ALPHA);
            } else {
                gl->disable(BLEND);
            }
            gl->depth_mask(!blend);
        }
        /* Opaque shadow casters need only position and depth. */
        int sample = m->texture && (lit || m->alpha_test);
        if (sample != textured) {
            textured = sample;
            (sample ? gl->enable : gl->disable)(TEXTURE_2D);
            if (lit)
                gl->uniform1f(gl->use_texture, (float)sample);
        }
        if (sample)
            gl->bind_texture(TEXTURE_2D, m->texture);
        if (alpha != m->alpha_test) {
            alpha = m->alpha_test;
            (alpha ? gl->enable : gl->disable)(ALPHA_TEST);
        }
        if (alpha)
            gl->alpha_func(GREATER, m->alpha_ref);
        if (lit) {
            gl->uniform4f(gl->response, m->ambient, m->diffuse, m->specular, m->shininess);
            gl->uniform3f(gl->emissive, m->emissive[0], m->emissive[1], m->emissive[2]);
        }
        gl->multi_draw(TRIANGLES, counts + start, UNSIGNED_INT, offsets + start, (int)(end - start));
        start = end;
    }
}
