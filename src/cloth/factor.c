#include "factor.h"

#include <string.h>

#include "arena.h"

#define SL_NONE UINT32_MAX

/* Ranges this small are not cut further. */
#define SL_DISSECTION_LEAF 12u
/* Each cut halves a range, so 2^20 vertices need at most 20 levels, and
 * every level leaves at most one range waiting. */
#define SL_DISSECTION_STACK 32u

static uint32_t sl_log2_ceil(uint32_t value)
{
    uint32_t bits = 0;
    while (bits < 31u && (1u << bits) < value) {
        bits++;
    }
    return bits;
}

void sl_factor_pool_size(sl_factor_pool *pool, uint32_t vertex_capacity,
                         uint32_t triangle_capacity)
{
    pool->vertex_capacity = vertex_capacity;
    /* Two vertices are coupled when they share an edge or are the wings of
     * one: at most 3 pairs per triangle (see bend_row_weight). */
    pool->entry_capacity = 3u * triangle_capacity;
    /* Measured use, up to 90,000 vertices: at most 5.5 rows and 86 panel
     * values per vertex on grids, 6 and 110 on tubes, whose separators are
     * twice as long. The worst shape took 61% of the panels, and the test
     * suite holds a tube and a folded sheet to 75%. */
    pool->row_capacity = 16u * vertex_capacity;
    pool->panel_capacity =
        vertex_capacity * (32u + 10u * sl_log2_ceil(vertex_capacity));
}

void sl_factor_pool_layout(sl_factor_pool *pool, uint32_t cloth_capacity,
                           unsigned char *base, size_t *cursor)
{
    const size_t v = pool->vertex_capacity;
    const size_t e = pool->entry_capacity;
    const size_t k = v + cloth_capacity;
#define SL_TAKE(field, count)                                                  \
    pool->field = sl_arena_take(base, cursor, (count), sizeof(*pool->field))
    SL_TAKE(order, v);
    SL_TAKE(diagonal, v);
    SL_TAKE(pivot_inv, v);
    SL_TAKE(super_begin, k);
    SL_TAKE(row_begin, k);
    SL_TAKE(panel_begin, k);
    SL_TAKE(rows, pool->row_capacity);
    SL_TAKE(panel, pool->panel_capacity);
    SL_TAKE(entry_vertex, 2u * e);
    SL_TAKE(entry_value, e);
    SL_TAKE(entry_slot, e);
    SL_TAKE(position, v);
    SL_TAKE(stamp, v);
    SL_TAKE(relative, v);
    SL_TAKE(child_head, v);
    SL_TAKE(child_next, v);
    SL_TAKE(row_scratch, 2u * v);
    SL_TAKE(key, v);
    SL_TAKE(adjacency_offset, v + 1u);
    SL_TAKE(adjacency, 2u * e);
    SL_TAKE(work, v);
#undef SL_TAKE
}

/* Heapsort of values, ascending by key[value] and then by value: a total
 * order, so the result does not depend on the algorithm. key may be NULL to
 * sort by value alone. */
static bool sl_sort_before(const float *key, uint32_t a, uint32_t b)
{
    if (key != NULL && key[a] < key[b]) {
        return true;
    }
    if (key != NULL && key[b] < key[a]) {
        return false;
    }
    return a < b;
}

static void sl_sort_sift(uint32_t *values, uint32_t root, uint32_t count,
                         const float *key)
{
    const uint32_t value = values[root];
    while (2u * root + 1u < count) {
        uint32_t child = 2u * root + 1u;
        if (child + 1u < count &&
            sl_sort_before(key, values[child], values[child + 1u])) {
            child++;
        }
        if (!sl_sort_before(key, value, values[child])) {
            break;
        }
        values[root] = values[child];
        root = child;
    }
    values[root] = value;
}

static void sl_sort(uint32_t *values, uint32_t count, const float *key)
{
    for (uint32_t i = count / 2u; i > 0u; i--) {
        sl_sort_sift(values, i - 1u, count, key);
    }
    for (uint32_t end = count; end > 1u; end--) {
        const uint32_t top = values[0];
        values[0] = values[end - 1u];
        values[end - 1u] = top;
        sl_sort_sift(values, 0u, end - 1u, key);
    }
}

/* Whether vertex v has a neighbour in the marked half. */
static bool sl_touches_side(const sl_factor_pool *pool, uint32_t v,
                            const uint32_t *side)
{
    for (uint32_t r = pool->adjacency_offset[v];
         r < pool->adjacency_offset[v + 1u]; r++) {
        if (side[pool->adjacency[r]] != 0u) {
            return true;
        }
    }
    return false;
}

/* Sorts a range along one axis (0 x, 1 y, 2 z) of the rest positions, marks
 * its upper half in side, and returns how many vertices of the lower half
 * touch it: the size of the separator this cut needs. */
static uint32_t sl_dissect_cut(sl_factor_pool *pool, uint32_t *range,
                               uint32_t count, const sl_vec3 *rest,
                               uint32_t axis, uint32_t *side)
{
    for (uint32_t i = 0; i < count; i++) {
        const sl_vec3 p = rest[range[i]];
        pool->key[range[i]] = (axis == 0u) ? p.x : (axis == 1u) ? p.y : p.z;
        side[range[i]] = 0u;
    }
    sl_sort(range, count, pool->key);
    const uint32_t half = count / 2u;
    for (uint32_t i = half; i < count; i++) {
        side[range[i]] = 1u;
    }
    uint32_t cut = 0;
    for (uint32_t i = 0; i < half; i++) {
        cut += sl_touches_side(pool, range[i], side) ? 1u : 0u;
    }
    return cut;
}

/* Fills order with cloth-local vertices by nested dissection: each range
 * becomes first half, second half, separator. The axis with the smallest
 * separator is cut; on a tube that need not be the longest one. */
static void sl_dissect(sl_factor_pool *pool, uint32_t *order, uint32_t n,
                       const sl_vec3 *rest)
{
    uint32_t stack[SL_DISSECTION_STACK][2];
    uint32_t depth = 0;
    uint32_t *side = pool->stamp; /* 1 in the second half of this range */
    for (uint32_t i = 0; i < n; i++) {
        order[i] = i;
        side[i] = 0u;
    }
    stack[depth][0] = 0u;
    stack[depth][1] = n;
    depth++;
    while (depth > 0u) {
        depth--;
        const uint32_t begin = stack[depth][0];
        const uint32_t count = stack[depth][1] - begin;
        uint32_t *range = order + begin;
        if (count <= SL_DISSECTION_LEAF) {
            continue;
        }
        uint32_t best = 0;
        uint32_t best_cut = SL_NONE;
        for (uint32_t axis = 0; axis < 3u; axis++) {
            const uint32_t cut =
                sl_dissect_cut(pool, range, count, rest, axis, side);
            if (cut < best_cut) {
                best_cut = cut;
                best = axis;
            }
        }
        (void)sl_dissect_cut(pool, range, count, rest, best, side);
        const uint32_t half = count / 2u;
        uint32_t *separator = pool->row_scratch;
        uint32_t cut = 0;
        uint32_t kept = 0;
        for (uint32_t i = 0; i < half; i++) {
            const uint32_t v = range[i];
            if (sl_touches_side(pool, v, side)) {
                separator[cut++] = v;
            } else {
                range[kept++] = v;
            }
        }
        for (uint32_t i = half; i < count; i++) {
            side[range[i]] = 0u;
            range[i - cut] = range[i];
        }
        memcpy(range + (count - cut), separator, cut * sizeof(*separator));
        SL_ASSERT(depth + 2u <= SL_DISSECTION_STACK);
        stack[depth][0] = begin + kept;
        stack[depth][1] = begin + count - cut;
        depth++;
        stack[depth][0] = begin;
        stack[depth][1] = begin + kept;
        depth++;
    }
}

/* Reorders by a postorder of the elimination tree: parent(j) is the first
 * row below the diagonal of column j of L. The fill stays the same, and
 * columns with nearly equal rows become neighbours, which supernodes need;
 * two layers of cloth over each other otherwise alternate. pool->position
 * is the inverse of order, before and after. */
static void sl_postorder(sl_factor_pool *pool, uint32_t *order, uint32_t n)
{
    uint32_t *parent = pool->relative;
    uint32_t *ancestor = pool->stamp; /* parent with shortened paths */
    uint32_t *head = pool->child_head;
    uint32_t *next = pool->child_next;
    uint32_t *out = pool->row_scratch;
    /* Liu's algorithm: row i links every subtree it reaches to i. */
    for (uint32_t i = 0; i < n; i++) {
        parent[i] = SL_NONE;
        ancestor[i] = SL_NONE;
        head[i] = SL_NONE;
        const uint32_t v = order[i];
        for (uint32_t r = pool->adjacency_offset[v];
             r < pool->adjacency_offset[v + 1u]; r++) {
            uint32_t j = pool->position[pool->adjacency[r]];
            while (j < i) {
                const uint32_t up = ancestor[j];
                ancestor[j] = i;
                if (up == SL_NONE) {
                    parent[j] = i;
                    break;
                }
                j = up;
            }
        }
    }
    /* Children in ascending order. */
    for (uint32_t i = n; i > 0u; i--) {
        const uint32_t up = parent[i - 1u];
        if (up != SL_NONE) {
            next[i - 1u] = head[up];
            head[up] = i - 1u;
        }
    }
    uint32_t count = 0;
    for (uint32_t root = 0; root < n; root++) {
        if (parent[root] != SL_NONE) {
            continue;
        }
        /* Down to the first child left, else emit and go up: 2 n steps. */
        for (uint32_t node = root; node != SL_NONE;) {
            const uint32_t child = head[node];
            if (child != SL_NONE) {
                head[node] = next[child];
                node = child;
            } else {
                out[count++] = order[node];
                node = parent[node];
            }
        }
    }
    SL_ASSERT(count == n);
    for (uint32_t i = 0; i < n; i++) {
        order[i] = out[i];
        pool->position[order[i]] = i;
    }
}

/* Appends to list the rows below position that column has: its matrix
 * entries and the rows of every supernode it follows in the elimination.
 * Rows already carrying mark are skipped. Returns the new count. */
static uint32_t sl_column_rows(sl_factor_pool *pool, const uint32_t *order,
                               uint32_t column, uint32_t mark, uint32_t *list,
                               uint32_t count)
{
    const uint32_t v = order[column];
    for (uint32_t r = pool->adjacency_offset[v];
         r < pool->adjacency_offset[v + 1u]; r++) {
        const uint32_t row = pool->position[pool->adjacency[r]];
        if (row > column && pool->stamp[row] != mark) {
            pool->stamp[row] = mark;
            list[count++] = row;
        }
    }
    for (uint32_t k = pool->child_head[column]; k != SL_NONE;
         k = pool->child_next[k]) {
        for (uint32_t r = pool->row_begin[pool->super_used + k];
             r < pool->row_begin[pool->super_used + k + 1u]; r++) {
            const uint32_t row = pool->rows[r];
            if (row > column && pool->stamp[row] != mark) {
                pool->stamp[row] = mark;
                list[count++] = row;
            }
        }
    }
    return count;
}

/* Finds the supernodes, their rows and the panel layout, column by column.
 * A column joins the supernode before it when it is that supernode's first
 * row and the zeros this stores stay near an eighth of the panel. */
static bool sl_find_supernodes(sl_factor_pool *pool, const uint32_t *order,
                               uint32_t n, uint32_t *super_count)
{
    uint32_t *super_begin = pool->super_begin + pool->super_used;
    uint32_t *row_begin = pool->row_begin + pool->super_used;
    uint32_t *panel_begin = pool->panel_begin + pool->super_used;
    uint32_t *list = pool->row_scratch;
    uint32_t supers = 0;
    uint32_t row_at = pool->row_used;
    uint32_t panel_at = pool->panel_used;
    for (uint32_t i = 0; i < n; i++) {
        pool->child_head[i] = SL_NONE;
        pool->stamp[i] = SL_NONE;
    }
    for (uint32_t begin = 0; begin < n;) {
        uint32_t end = begin + 1u;
        uint64_t zeros = 0;
        uint32_t count = sl_column_rows(pool, order, begin, begin, list, 0u);
        while (end < n && end - begin < SL_FACTOR_SUPER_MAX &&
               pool->stamp[end] == begin) {
            /* The next column's rows: these, less itself, plus its own. */
            const uint32_t more =
                sl_column_rows(pool, order, end, begin, list, count);
            const uint64_t width = (uint64_t)(end - begin) + 1u;
            const uint64_t below = more - (width - 1u);
            const uint64_t added = (width - 1u) * (more - count);
            const uint64_t dense =
                width * (width - 1u) / 2u + width * (below + 1u);
            if (8u * (zeros + added) > dense + 64u) {
                for (uint32_t i = count; i < more; i++) {
                    pool->stamp[list[i]] = SL_NONE;
                }
                break;
            }
            zeros += added;
            count = more;
            end++;
        }
        /* list holds every row past begin; drop the supernode's own. */
        uint32_t below = 0;
        for (uint32_t i = 0; i < count; i++) {
            if (list[i] >= end) {
                list[below++] = list[i];
            }
        }
        sl_sort(list, below, NULL);
        const uint32_t width = end - begin;
        const uint64_t panel = (uint64_t)width * (width + below);
        if (below > pool->row_capacity - row_at ||
            panel > pool->panel_capacity - panel_at) {
            return false;
        }
        super_begin[supers] = begin;
        row_begin[supers] = row_at;
        panel_begin[supers] = panel_at;
        memcpy(pool->rows + row_at, list, below * sizeof(*list));
        row_at += below;
        panel_at += (uint32_t)panel;
        row_begin[supers + 1u] = row_at;
        if (below > 0u) {
            pool->child_next[supers] = pool->child_head[list[0]];
            pool->child_head[list[0]] = supers;
        }
        supers++;
        begin = end;
    }
    super_begin[supers] = n;
    panel_begin[supers] = panel_at;
    *super_count = supers;
    return true;
}

bool sl_factor_analyze(sl_factor_pool *pool, uint32_t vertex_offset, uint32_t n,
                       const sl_vec3 *rest, sl_factor *factor)
{
    SL_ASSERT(n > 0u && n <= pool->vertex_capacity - vertex_offset);
    uint32_t *order = pool->order + vertex_offset;
    sl_dissect(pool, order, n, rest);
    for (uint32_t i = 0; i < n; i++) {
        pool->position[order[i]] = i;
    }
    sl_postorder(pool, order, n);
    uint32_t supers = 0;
    if (!sl_find_supernodes(pool, order, n, &supers)) {
        return false;
    }
    /* Where each matrix entry goes. relative maps a row to its row in the
     * current supernode's panel. */
    const uint32_t *super_begin = pool->super_begin + pool->super_used;
    const uint32_t *row_begin = pool->row_begin + pool->super_used;
    const uint32_t *panel_begin = pool->panel_begin + pool->super_used;
    uint32_t entries = pool->entry_used;
    for (uint32_t k = 0; k < supers; k++) {
        const uint32_t begin = super_begin[k];
        const uint32_t width = super_begin[k + 1u] - begin;
        for (uint32_t i = 0; i < width; i++) {
            pool->relative[begin + i] = i;
        }
        for (uint32_t r = row_begin[k]; r < row_begin[k + 1u]; r++) {
            pool->relative[pool->rows[r]] = width + (r - row_begin[k]);
        }
        for (uint32_t c = 0; c < width; c++) {
            const uint32_t v = order[begin + c];
            pool->diagonal[vertex_offset + begin + c] =
                panel_begin[k] + c * width + c;
            for (uint32_t r = pool->adjacency_offset[v];
                 r < pool->adjacency_offset[v + 1u]; r++) {
                const uint32_t w = pool->adjacency[r];
                if (pool->position[w] < begin + c) {
                    continue;
                }
                SL_ASSERT(entries < pool->entry_capacity);
                pool->entry_vertex[2u * entries] = v;
                pool->entry_vertex[2u * entries + 1u] = w;
                pool->entry_slot[entries] =
                    panel_begin[k] + pool->relative[pool->position[w]] * width +
                    c;
                entries++;
            }
        }
    }
    factor->vertex_offset = vertex_offset;
    factor->vertex_count = n;
    factor->super_offset = pool->super_used;
    factor->super_count = supers;
    factor->entry_offset = pool->entry_used;
    factor->entry_count = entries - pool->entry_used;
    pool->entry_used = entries;
    pool->row_used = row_begin[supers];
    pool->panel_used = panel_begin[supers];
    pool->super_used += supers + 1u;
    return true;
}

/* Sum of a[i] * b[i], four sums side by side. */
static inline float sl_dot_lanes(const float *a, const float *b, uint32_t count)
{
    float sum[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    uint32_t i = 0;
    for (; i + 4u <= count; i += 4u) {
        for (uint32_t l = 0; l < 4u; l++) {
            sum[l] += a[i + l] * b[i + l];
        }
    }
    float rest = 0.0f;
    for (; i < count; i++) {
        rest += a[i] * b[i];
    }
    return (sum[0] + sum[1]) + (sum[2] + sum[3]) + rest;
}

/* Factors one supernode's panel in place: L below the diagonal, 1 / D in
 * pivot_inv. */
static void sl_panel_factor(float *panel, uint32_t width, uint32_t height,
                            float *pivot_inv)
{
    float column[SL_FACTOR_SUPER_MAX];
    for (uint32_t c = 0; c < width; c++) {
        /* Exact pivots are at least the vertex's inertia, so rounding alone
         * can bring one to zero or below. L is only a preconditioner: any
         * positive pivot keeps the solver's steps descending. */
        const float pivot = sl_max(panel[c * width + c], SL_EPSILON);
        const float inverse = 1.0f / pivot;
        pivot_inv[c] = inverse;
        for (uint32_t i = c + 1u; i < width; i++) {
            column[i] = panel[i * width + c] * inverse;
        }
        for (uint32_t i = c + 1u; i < height; i++) {
            float *row = panel + (size_t)i * width;
            const float value = row[c];
            row[c] = value * inverse;
            const uint32_t end = (i < width) ? i + 1u : width;
            for (uint32_t j = c + 1u; j < end; j++) {
                row[j] -= value * column[j];
            }
        }
    }
}

/* Subtracts supernode k's contribution from every later panel it reaches.
 * Its rows are cut into groups owned by one target supernode each. */
static void sl_panel_update(sl_factor_pool *pool, const sl_factor *f,
                            uint32_t k)
{
    const uint32_t *super_begin = pool->super_begin + f->super_offset;
    const uint32_t *row_begin = pool->row_begin + f->super_offset;
    const uint32_t *panel_begin = pool->panel_begin + f->super_offset;
    const uint32_t width = super_begin[k + 1u] - super_begin[k];
    const uint32_t below = row_begin[k + 1u] - row_begin[k];
    const uint32_t *rows = pool->rows + row_begin[k];
    const float *own = pool->panel + panel_begin[k] + (size_t)width * width;
    const float *pivot_inv =
        pool->pivot_inv + f->vertex_offset + super_begin[k];
    float scaled[SL_FACTOR_SUPER_MAX];
    uint32_t target = k;
    for (uint32_t first = 0; first < below;) {
        while (rows[first] >= super_begin[target + 1u]) {
            target++;
        }
        const uint32_t base = super_begin[target];
        const uint32_t target_width = super_begin[target + 1u] - base;
        const uint32_t *target_rows = pool->rows + row_begin[target];
        float *panel = pool->panel + panel_begin[target];
        uint32_t last = first;
        uint32_t at = 0;
        for (uint32_t i = first; i < below; i++) {
            if (rows[i] < base + target_width) {
                pool->relative[i] = rows[i] - base;
                last = i + 1u;
                continue;
            }
            while (target_rows[at] != rows[i]) {
                at++;
            }
            pool->relative[i] = target_width + at;
        }
        for (uint32_t j = first; j < last; j++) {
            const float *right = own + (size_t)j * width;
            for (uint32_t c = 0; c < width; c++) {
                /* L D, with D = 1 / pivot_inv. */
                scaled[c] =
                    (pivot_inv[c] > 0.0f) ? right[c] / pivot_inv[c] : 0.0f;
            }
            const uint32_t column = pool->relative[j];
            for (uint32_t i = j; i < below; i++) {
                panel[(size_t)pool->relative[i] * target_width + column] -=
                    sl_dot_lanes(own + (size_t)i * width, scaled, width);
            }
        }
        first = last;
    }
}

void sl_factor_compute(sl_factor_pool *pool, const sl_factor *f,
                       const float *diagonal, const uint8_t *pinned)
{
    const uint32_t *super_begin = pool->super_begin + f->super_offset;
    const uint32_t *row_begin = pool->row_begin + f->super_offset;
    const uint32_t *panel_begin = pool->panel_begin + f->super_offset;
    const uint32_t *order = pool->order + f->vertex_offset;
    float *pivot_inv = pool->pivot_inv + f->vertex_offset;
    memset(pool->panel + panel_begin[0], 0,
           (size_t)(panel_begin[f->super_count] - panel_begin[0]) *
               sizeof(*pool->panel));
    for (uint32_t i = 0; i < f->vertex_count; i++) {
        pool->panel[pool->diagonal[f->vertex_offset + i]] =
            (pinned[order[i]] != 0u) ? 1.0f : diagonal[order[i]];
    }
    for (uint32_t e = f->entry_offset; e < f->entry_offset + f->entry_count;
         e++) {
        const uint32_t *v = pool->entry_vertex + 2u * e;
        if (pinned[v[0]] == 0u && pinned[v[1]] == 0u) {
            pool->panel[pool->entry_slot[e]] = pool->entry_value[e];
        }
    }
    for (uint32_t k = 0; k < f->super_count; k++) {
        const uint32_t width = super_begin[k + 1u] - super_begin[k];
        sl_panel_factor(pool->panel + panel_begin[k], width,
                        width + (row_begin[k + 1u] - row_begin[k]),
                        pivot_inv + super_begin[k]);
        sl_panel_update(pool, f, k);
    }
    for (uint32_t i = 0; i < f->vertex_count; i++) {
        if (pinned[order[i]] != 0u) {
            pivot_inv[i] = 0.0f;
        }
    }
}

/* a -= b * scale */
static inline void sl_lane4_sub(sl_lane4 *a, const sl_lane4 *b, float scale)
{
    for (uint32_t l = 0; l < 4u; l++) {
        a->v[l] -= b->v[l] * scale;
    }
}

/* L w = w for one supernode: its own columns, then the rows below, four
 * columns at a time. */
static void sl_super_forward(sl_lane4 *restrict w, uint32_t begin,
                             uint32_t width, const uint32_t *restrict rows,
                             uint32_t below, const float *restrict panel)
{
    sl_lane4 own[SL_FACTOR_SUPER_MAX];
    for (uint32_t i = 0; i < width; i++) {
        sl_lane4 y = w[begin + i];
        for (uint32_t c = 0; c < i; c++) {
            sl_lane4_sub(&y, &own[c], panel[i * width + c]);
        }
        own[i] = y;
        w[begin + i] = y;
    }
    const float *restrict body = panel + (size_t)width * width;
    uint32_t c = 0;
    for (; c + 4u <= width; c += 4u) {
        const sl_lane4 a = own[c];
        const sl_lane4 b = own[c + 1u];
        const sl_lane4 d = own[c + 2u];
        const sl_lane4 e = own[c + 3u];
        for (uint32_t i = 0; i < below; i++) {
            const float *p = body + (size_t)i * width + c;
            sl_lane4 *y = &w[rows[i]];
            for (uint32_t l = 0; l < 4u; l++) {
                y->v[l] -= (a.v[l] * p[0] + b.v[l] * p[1]) +
                           (d.v[l] * p[2] + e.v[l] * p[3]);
            }
        }
    }
    for (; c < width; c++) {
        for (uint32_t i = 0; i < below; i++) {
            sl_lane4_sub(&w[rows[i]], &own[c], body[(size_t)i * width + c]);
        }
    }
}

/* L^T w = D^-1 w for one supernode. */
static void sl_super_backward(sl_lane4 *restrict w, uint32_t begin,
                              uint32_t width, const uint32_t *restrict rows,
                              uint32_t below, const float *restrict panel,
                              const float *restrict pivot_inv)
{
    sl_lane4 own[SL_FACTOR_SUPER_MAX];
    for (uint32_t i = 0; i < width; i++) {
        for (uint32_t l = 0; l < 4u; l++) {
            own[i].v[l] = w[begin + i].v[l] * pivot_inv[i];
        }
    }
    const float *restrict body = panel + (size_t)width * width;
    uint32_t c = 0;
    for (; c + 4u <= width; c += 4u) {
        sl_lane4 a = own[c];
        sl_lane4 b = own[c + 1u];
        sl_lane4 d = own[c + 2u];
        sl_lane4 e = own[c + 3u];
        for (uint32_t i = 0; i < below; i++) {
            const float *p = body + (size_t)i * width + c;
            const sl_lane4 y = w[rows[i]];
            sl_lane4_sub(&a, &y, p[0]);
            sl_lane4_sub(&b, &y, p[1]);
            sl_lane4_sub(&d, &y, p[2]);
            sl_lane4_sub(&e, &y, p[3]);
        }
        own[c] = a;
        own[c + 1u] = b;
        own[c + 2u] = d;
        own[c + 3u] = e;
    }
    for (; c < width; c++) {
        for (uint32_t i = 0; i < below; i++) {
            sl_lane4_sub(&own[c], &w[rows[i]], body[(size_t)i * width + c]);
        }
    }
    for (uint32_t i = width; i > 0u; i--) {
        const sl_lane4 y = own[i - 1u];
        for (uint32_t j = 0; j + 1u < i; j++) {
            sl_lane4_sub(&own[j], &y, panel[(i - 1u) * width + j]);
        }
        w[begin + i - 1u] = y;
    }
}

void sl_factor_solve(sl_factor_pool *pool, const sl_factor *f,
                     const sl_lane4 *b, sl_lane4 *x)
{
    const uint32_t *super_begin = pool->super_begin + f->super_offset;
    const uint32_t *row_begin = pool->row_begin + f->super_offset;
    const uint32_t *panel_begin = pool->panel_begin + f->super_offset;
    const uint32_t *order = pool->order + f->vertex_offset;
    const float *pivot_inv = pool->pivot_inv + f->vertex_offset;
    sl_lane4 *w = pool->work;
    for (uint32_t i = 0; i < f->vertex_count; i++) {
        w[i] = b[order[i]];
    }
    for (uint32_t k = 0; k < f->super_count; k++) {
        const uint32_t begin = super_begin[k];
        sl_super_forward(
            w, begin, super_begin[k + 1u] - begin, pool->rows + row_begin[k],
            row_begin[k + 1u] - row_begin[k], pool->panel + panel_begin[k]);
    }
    for (uint32_t k = f->super_count; k > 0u; k--) {
        const uint32_t begin = super_begin[k - 1u];
        sl_super_backward(w, begin, super_begin[k] - begin,
                          pool->rows + row_begin[k - 1u],
                          row_begin[k] - row_begin[k - 1u],
                          pool->panel + panel_begin[k - 1u], pivot_inv + begin);
    }
    for (uint32_t i = 0; i < f->vertex_count; i++) {
        x[order[i]] = w[i];
    }
}
