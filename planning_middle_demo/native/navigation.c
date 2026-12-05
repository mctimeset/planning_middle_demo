/* Optional exact grid kernels. Build without fast-math or FP contraction. */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <limits.h>

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

typedef struct { double f, g; int32_t node; } Item;
typedef struct { Item *items; size_t size, capacity; } Heap;

static int before(Item a, Item b) {
    if (a.f != b.f) return a.f < b.f;
    if (a.g != b.g) return a.g > b.g;
    return a.node < b.node;
}

static int push(Heap *heap, Item value) {
    if (heap->size == heap->capacity) {
        size_t capacity = heap->capacity ? heap->capacity * 2 : 1024;
        if (capacity < heap->capacity || capacity > SIZE_MAX / sizeof(Item)) return 0;
        Item *items = (Item *)realloc(heap->items, capacity * sizeof(Item));
        if (!items) return 0;
        heap->items = items;
        heap->capacity = capacity;
    }
    size_t index = heap->size++;
    while (index) {
        size_t parent = (index - 1) / 2;
        if (!before(value, heap->items[parent])) break;
        heap->items[index] = heap->items[parent];
        index = parent;
    }
    heap->items[index] = value;
    return 1;
}

static Item pop(Heap *heap) {
    Item result = heap->items[0];
    Item last = heap->items[--heap->size];
    size_t index = 0;
    while (index * 2 + 1 < heap->size) {
        size_t child = index * 2 + 1;
        if (child + 1 < heap->size && before(heap->items[child + 1], heap->items[child])) child++;
        if (!before(heap->items[child], last)) break;
        heap->items[index] = heap->items[child];
        index = child;
    }
    if (heap->size) heap->items[index] = last;
    return result;
}

static double heuristic(int i, int j, int gi, int gj, double delta) {
    int dx = abs(i - gi), dy = abs(j - gj);
    return (dx + dy) + delta * (dx < dy ? dx : dy);
}

EXPORT int nav_version(void) { return 1; }
EXPORT void nav_free(void *memory) { free(memory); }

/* status: 0 success, 1 unreachable, 2 allocation failure, 3 invalid input. */
EXPORT int32_t *nav_astar(const uint8_t *blocked, int nx, int ny,
        int start, int goal, double diagonal, double delta,
        size_t *length, int *status) {
    *length = 0;
    *status = 3;
    uint64_t wide = (uint64_t)(unsigned)nx * (uint64_t)(unsigned)ny;
    if (!blocked || nx <= 0 || ny <= 0 || wide > 25000000 ||
            start < 0 || goal < 0 || (uint64_t)start >= wide || (uint64_t)goal >= wide) return NULL;
    size_t n = (size_t)wide;
    if (blocked[start] || blocked[goal]) { *status = 1; return NULL; }
    uint8_t *seen = (uint8_t *)calloc(n, 1);
    double *cost = (double *)malloc(n * sizeof(double));
    int32_t *parent = (int32_t *)malloc(n * sizeof(int32_t));
    Heap heap = {0};
    int32_t *path = NULL;
    int gi = goal % nx, gj = goal / nx;
    const int di[8] = {1,-1,0,0,1,1,-1,-1};
    const int dj[8] = {0,0,1,-1,1,-1,1,-1};
    *status = 2;
    if (!seen || !cost || !parent) goto cleanup;
    seen[start] = 1; cost[start] = 0.0; parent[start] = -1;
    if (!push(&heap, (Item){heuristic(start % nx,start / nx,gi,gj,delta),0.0,start})) goto cleanup;
    int found = 0;
    while (heap.size) {
        Item current = pop(&heap);
        int node = current.node;
        if (current.g > cost[node] + 1e-9) continue;
        if (node == goal) { found = 1; break; }
        int i = node % nx, j = node / nx;
        for (int k = 0; k < 8; k++) {
            int ni = i + di[k], nj = j + dj[k];
            if (ni < 0 || ni >= nx || nj < 0 || nj >= ny) continue;
            int next = nj * nx + ni;
            if (blocked[next]) continue;
            if (di[k] && dj[k] && (blocked[j * nx + ni] || blocked[nj * nx + i])) continue;
            double next_cost = current.g + (k < 4 ? 1.0 : diagonal);
            if (!seen[next] || next_cost + 1e-9 < cost[next]) {
                seen[next] = 1; cost[next] = next_cost; parent[next] = node;
                double estimate = next_cost + heuristic(ni,nj,gi,gj,delta);
                if (!push(&heap, (Item){estimate,next_cost,next})) goto cleanup;
            }
        }
    }
    if (!found) { *status = 1; goto cleanup; }
    size_t count = 0;
    int node = goal;
    while (node >= 0 && count <= n) { count++; node = parent[node]; }
    if (count > n || node != -1) { *status = 3; goto cleanup; }
    path = (int32_t *)malloc(count * sizeof(int32_t));
    if (!path) goto cleanup;
    node = goal;
    for (size_t i = count; i; i--) { path[i - 1] = node; node = parent[node]; }
    *length = count; *status = 0;
cleanup:
    free(seen); free(cost); free(parent); free(heap.items);
    return path;
}

typedef int (*ExactHit)(double, double);

static double point_segment(double x,double y,double ax,double ay,double bx,double by) {
    double dx=bx-ax,dy=by-ay;
    if (fabs(dx)<1e-12 && fabs(dy)<1e-12) return hypot(x-ax,y-ay);
    double t=((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy);
    t=fmax(0.0,fmin(1.0,t));
    return hypot(x-(ax+t*dx),y-(ay+t*dy));
}

static int maybe_inside(double x,double y,const double *points,int count,double tolerance) {
    int inside=0,j=count-1;
    for (int i=0;i<count;i++) {
        double ax=points[2*j],ay=points[2*j+1],bx=points[2*i],by=points[2*i+1];
        double cross=(bx-ax)*(y-ay)-(by-ay)*(x-ax);
        if (fabs(cross)<1e-8 && fmin(ax,bx)-tolerance<=x && x<=fmax(ax,bx)+tolerance &&
                fmin(ay,by)-tolerance<=y && y<=fmax(ay,by)+tolerance) return 1;
        if ((by>y)!=(ay>y)) {
            double crossing=(ax-bx)*(y-by)/(ay-by+1e-30)+bx;
            if (fabs(x-crossing)<=tolerance) return 1;
            if (x<crossing) inside=!inside;
        }
        j=i;
    }
    return inside;
}

/* Only certify clear segments. Intersections, close calls and uncertainty
   return to the existing Python polygon-distance implementation. */
EXPORT int nav_segment_clear(double x,double y,double end_x,double end_y,
        const double *points,int count,double threshold,double tolerance) {
    if (!points || count<3 || !isfinite(threshold) || threshold<0) return 0;
    if (maybe_inside(x,y,points,count,tolerance) ||
            maybe_inside(end_x,end_y,points,count,tolerance)) return 0;
    double dx=end_x-x,dy=end_y-y;
    double padding=threshold+tolerance;
    double left=(x<end_x?x:end_x)-padding,right=(x>end_x?x:end_x)+padding;
    double bottom=(y<end_y?y:end_y)-padding,top=(y>end_y?y:end_y)+padding;
    for (int i=0;i<count;i++) {
        int j=(i+1)%count;
        double ax=points[2*i],ay=points[2*i+1],bx=points[2*j],by=points[2*j+1];
        if ((ax>bx?ax:bx)<left || (ax<bx?ax:bx)>right ||
                (ay>by?ay:by)<bottom || (ay<by?ay:by)>top) continue;
        double sx=bx-ax,sy=by-ay,qx=ax-x,qy=ay-y;
        double denominator=dx*sy-dy*sx;
        if (fabs(denominator)>1e-12) {
            double t=(qx*sy-qy*sx)/denominator,u=(qx*dy-qy*dx)/denominator;
            if (-1e-12<=t && t<=1.0+1e-12 && -1e-12<=u && u<=1.0+1e-12) return 0;
        }
        if (point_segment(x,y,ax,ay,bx,by)<=threshold+tolerance ||
                point_segment(end_x,end_y,ax,ay,bx,by)<=threshold+tolerance ||
                point_segment(ax,ay,x,y,end_x,end_y)<=threshold+tolerance ||
                point_segment(bx,by,x,y,end_x,end_y)<=threshold+tolerance) return 0;
    }
    return 1;
}

EXPORT int nav_mark_edge(uint8_t *blocked, int nx, int ny,
        double x0, double y0, double cell, double margin,
        double ax, double ay, double bx, double by, double tolerance, ExactHit exact) {
    if (!blocked || nx <= 0 || ny <= 0 || (uint64_t)(unsigned)nx * (unsigned)ny > 25000000 ||
            !(cell > 0) || !(margin >= 0) || !exact ||
            !isfinite(x0) || !isfinite(y0) || !isfinite(cell) || !isfinite(margin) ||
            !isfinite(ax) || !isfinite(ay) || !isfinite(bx) || !isfinite(by)) return 0;
    double dx = bx - ax, dy = by - ay;
    double bottom = fmin(ay,by) - margin, top = fmax(ay,by) + margin;
    if (!isfinite(dx*dx+dy*dy) || !isfinite(bottom) || !isfinite(top)) return 0;
    int lower_row = (int)fmin(ny,fmax(0.0,floor((bottom-y0)/cell)-1));
    int upper_row = (int)fmax(-1.0,fmin(ny-1,ceil((top-y0)/cell)+1));
    double threshold = margin + 1e-9;
    int degenerate = fabs(dx) < 1e-12 && fabs(dy) < 1e-12;
    for (int row = lower_row; row <= upper_row; row++) {
        double y = y0 + (row + 0.5) * cell;
        if (y < bottom || y > top) continue;
        double p, q;
        if (dy != 0) {
            double first = (y-margin-ay)/dy, second = (y+margin-ay)/dy;
            double lower = fmax(0.0,fmin(first,second)), upper = fmin(1.0,fmax(first,second));
            if (lower > upper) continue;
            p = ax + lower * dx; q = ax + upper * dx;
        } else { p = ax; q = bx; }
        double left = fmin(p,q)-margin, right = fmax(p,q)+margin;
        int lo = (int)fmin(nx,fmax(0.0,floor((left-x0)/cell)-1));
        int hi = (int)fmax(-1.0,fmin(nx-1,ceil((right-x0)/cell)+1));
        for (int column = lo; column <= hi; column++) {
            size_t index = (size_t)row * nx + column;
            double x = x0 + (column + 0.5) * cell;
            if (blocked[index] || x < left || x > right) continue;
            double distance;
            if (degenerate) distance = hypot(x-ax,y-ay);
            else {
                double t = ((x-ax)*dx + (y-ay)*dy)/(dx*dx+dy*dy);
                t = fmax(0.0,fmin(1.0,t));
                distance = hypot(x-(ax+t*dx),y-(ay+t*dy));
            }
            /* Python's correctly rounded hypot remains authoritative at the
               threshold; ordinary cells need no Python callback. */
            if (fabs(distance-threshold) <= tolerance) {
                if (exact(x,y)) blocked[index] = 1;
            } else if (distance < threshold) blocked[index] = 1;
        }
    }
    return 1;
}
