/* Physical RAM/SWAP device and frame-list management. */
#include "mm64.h"
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void free_frame_list(struct framephy_struct *node)
{
    while (node != NULL) {
        struct framephy_struct *next = node->fp_next;
        free(node);
        node = next;
    }
}

static int frame_is_free_locked(const struct memphy_struct *mp, addr_t fpn)
{
    const struct framephy_struct *node;
    for (node = mp->free_fp_list; node != NULL; node = node->fp_next)
        if (node->fpn == fpn)
            return 1;
    return 0;
}

static void remove_used_locked(struct memphy_struct *mp, addr_t fpn)
{
    struct framephy_struct *prev = NULL;
    struct framephy_struct *node = mp->used_fp_list;

    while (node != NULL) {
        if (node->fpn == fpn) {
            if (prev != NULL)
                prev->fp_next = node->fp_next;
            else
                mp->used_fp_list = node->fp_next;
            if (mp->used_fp_tail == node)
                mp->used_fp_tail = prev;
            free(node);
            return;
        }
        prev = node;
        node = node->fp_next;
    }
}

int MEMPHY_lock(struct memphy_struct *mp)
{
    if (mp == NULL || mp->lock_impl == NULL || !mp->lock_initialized)
        return -1;
    return pthread_mutex_lock((pthread_mutex_t *)mp->lock_impl);
}

int MEMPHY_unlock(struct memphy_struct *mp)
{
    if (mp == NULL || mp->lock_impl == NULL || !mp->lock_initialized)
        return -1;
    return pthread_mutex_unlock((pthread_mutex_t *)mp->lock_impl);
}

int MEMPHY_destroy(struct memphy_struct *mp)
{
    if (mp == NULL)
        return -1;
    if (mp->lock_impl != NULL) {
        if (mp->lock_initialized)
            (void)pthread_mutex_destroy((pthread_mutex_t *)mp->lock_impl);
        free(mp->lock_impl);
        mp->lock_impl = NULL;
    }
    mp->lock_initialized = 0;
    return 0;
}

int MEMPHY_read(struct memphy_struct *mp, addr_t addr, BYTE *value)
{
    addr_t effective;
    if (mp == NULL || value == NULL || mp->storage == NULL || mp->maxsz == 0)
        return -1;

    if (MEMPHY_lock(mp) != 0)
        return -1;
    if (mp->rdmflg) {
        effective = addr;
    } else {
        effective = mp->cursor;
    }

    if (effective >= mp->maxsz) {
        MEMPHY_unlock(mp);
        return -1;
    }

    *value = mp->storage[effective];
    if (!mp->rdmflg)
        mp->cursor = (effective + 1U) % mp->maxsz;
    MEMPHY_unlock(mp);
    return 0;
}

int MEMPHY_write(struct memphy_struct *mp, addr_t addr, BYTE data)
{
    addr_t effective;
    if (mp == NULL || mp->storage == NULL || mp->maxsz == 0)
        return -1;

    if (MEMPHY_lock(mp) != 0)
        return -1;
    if (mp->rdmflg) {
        effective = addr;
    } else {
        effective = mp->cursor;
    }

    if (effective >= mp->maxsz) {
        MEMPHY_unlock(mp);
        return -1;
    }

    mp->storage[effective] = data;
    if (!mp->rdmflg)
        mp->cursor = (effective + 1U) % mp->maxsz;
    MEMPHY_unlock(mp);
    return 0;
}

/* Build the initial free-frame list. A device smaller than one page is valid
 * but contributes no complete frames (for example, an obsolete 1 KiB test). */
int MEMPHY_format(struct memphy_struct *mp, int pagesz)
{
    addr_t frame_count, i;
    struct framephy_struct *head = NULL;
    struct framephy_struct *tail = NULL;

    if (mp == NULL || pagesz <= 0)
        return -1;

    frame_count = mp->maxsz / (addr_t)pagesz;
    for (i = 0; i < frame_count; ++i) {
        struct framephy_struct *node = (struct framephy_struct *)calloc(1, sizeof(*node));
        if (node == NULL) {
            free_frame_list(head);
            return -1;
        }
        node->fpn = i;
        if (tail != NULL)
            tail->fp_next = node;
        else
            head = node;
        tail = node;
    }

    free_frame_list(mp->free_fp_list);
    free_frame_list(mp->used_fp_list);
    mp->free_fp_list = head;
    mp->used_fp_list = NULL;
    mp->used_fp_tail = NULL;
    return 0;
}

int MEMPHY_get_freefp(struct memphy_struct *mp, addr_t *retfpn)
{
    struct framephy_struct *node;
    if (mp == NULL || retfpn == NULL)
        return -1;

    if (MEMPHY_lock(mp) != 0)
        return -1;
    node = mp->free_fp_list;
    if (node == NULL) {
        MEMPHY_unlock(mp);
        return -1;
    }

    mp->free_fp_list = node->fp_next;
    *retfpn = node->fpn;
    free(node);
    MEMPHY_unlock(mp);
    return 0;
}

int MEMPHY_put_freefp(struct memphy_struct *mp, addr_t fpn)
{
    struct framephy_struct *node;
    if (mp == NULL || mp->maxsz < PAGING_PAGESZ ||
        fpn >= mp->maxsz / PAGING_PAGESZ)
        return -1;

    if (MEMPHY_lock(mp) != 0)
        return -1;
    if (frame_is_free_locked(mp, fpn)) {
        MEMPHY_unlock(mp);
        return 0;
    }

    remove_used_locked(mp, fpn);
    node = (struct framephy_struct *)calloc(1, sizeof(*node));
    if (node == NULL) {
        MEMPHY_unlock(mp);
        return -1;
    }
    node->fpn = fpn;
    node->fp_next = mp->free_fp_list;
    mp->free_fp_list = node;
    MEMPHY_unlock(mp);
    return 0;
}

int MEMPHY_mark_usedfp(struct memphy_struct *mp, addr_t fpn,
                       struct mm_struct *owner, addr_t pgn)
{
    struct framephy_struct *node;
    struct framephy_struct *cur;
    if (mp == NULL || mp->maxsz < PAGING_PAGESZ ||
        fpn >= mp->maxsz / PAGING_PAGESZ)
        return -1;

    if (MEMPHY_lock(mp) != 0)
        return -1;
    for (cur = mp->used_fp_list; cur != NULL; cur = cur->fp_next) {
        if (cur->fpn == fpn) {
            cur->owner = owner;
            cur->pgn = pgn;
            MEMPHY_unlock(mp);
            return 0;
        }
    }
    if (frame_is_free_locked(mp, fpn)) {
        struct framephy_struct *prev = NULL;
        cur = mp->free_fp_list;
        while (cur != NULL && cur->fpn != fpn) {
            prev = cur;
            cur = cur->fp_next;
        }
        if (cur != NULL) {
            if (prev != NULL)
                prev->fp_next = cur->fp_next;
            else
                mp->free_fp_list = cur->fp_next;
            free(cur);
        }
    }

    node = (struct framephy_struct *)calloc(1, sizeof(*node));
    if (node == NULL) {
        MEMPHY_unlock(mp);
        return -1;
    }
    node->fpn = fpn;
    node->owner = owner;
    node->pgn = pgn;
    if (mp->used_fp_tail != NULL)
        mp->used_fp_tail->fp_next = node;
    else
        mp->used_fp_list = node;
    mp->used_fp_tail = node;
    MEMPHY_unlock(mp);
    return 0;
}

/* Take the oldest evictable frame. Frames pinned for DMA and frames owned by
 * the shared kernel address space (kmalloc memory) are never evicted. */
int MEMPHY_take_oldest_usedfp(struct memphy_struct *mp, addr_t *retfpn,
                              struct mm_struct **owner, addr_t *pgn)
{
    struct framephy_struct *node, *prev = NULL;
    if (mp == NULL || retfpn == NULL || owner == NULL || pgn == NULL)
        return -1;

    if (MEMPHY_lock(mp) != 0)
        return -1;
    for (node = mp->used_fp_list; node != NULL; prev = node, node = node->fp_next) {
        if (node->pins > 0)
            continue;
        if (node->owner != NULL && node->owner->owner == NULL)
            continue; /* kernel memory is non-swappable */
        break;
    }
    if (node == NULL) {
        MEMPHY_unlock(mp);
        return -1;
    }
    if (prev != NULL)
        prev->fp_next = node->fp_next;
    else
        mp->used_fp_list = node->fp_next;
    if (mp->used_fp_tail == node)
        mp->used_fp_tail = prev;
    *retfpn = node->fpn;
    *owner = node->owner;
    *pgn = node->pgn;
    free(node);
    MEMPHY_unlock(mp);
    return 0;
}

/* Adjust the pin count of a used frame. Returns -1 if the frame is not tracked. */
int MEMPHY_pin(struct memphy_struct *mp, addr_t fpn, int delta)
{
    struct framephy_struct *node;
    int rc = -1;
    if (mp == NULL || MEMPHY_lock(mp) != 0)
        return -1;
    for (node = mp->used_fp_list; node != NULL; node = node->fp_next) {
        if (node->fpn == fpn) {
            node->pins += delta;
            if (node->pins < 0)
                node->pins = 0;
            rc = 0;
            break;
        }
    }
    MEMPHY_unlock(mp);
    return rc;
}

/* Claim `count` physically consecutive free frames in one atomic step
 * (first-fit). Frame i is recorded as used by `owner` for page first_pgn+i. */
int MEMPHY_alloc_contiguous(struct memphy_struct *mp, addr_t count,
                            struct mm_struct *owner, addr_t first_pgn,
                            addr_t *first_fpn)
{
    addr_t total, i, run = 0, start = UINT64_MAX;
    struct framephy_struct *node, **link;
    unsigned char *available;

    if (!mp || !owner || !first_fpn || count == 0)
        return -1;
    total = mp->maxsz / PAGING_PAGESZ;
    if (count > total || MEMPHY_lock(mp) != 0)
        return -1;
    available = calloc(total, 1);
    if (!available) {
        MEMPHY_unlock(mp);
        return -1;
    }
    for (node = mp->free_fp_list; node; node = node->fp_next)
        available[node->fpn] = 1;

    /* A shared boundary page fixes the physical start of the whole run. */
    for (node = mp->used_fp_list; node; node = node->fp_next) {
        if (node->owner != owner || node->pgn < first_pgn)
            continue;
        addr_t offset = node->pgn - first_pgn;
        if (offset >= count)
            continue;
        if (node->fpn < offset ||
            (start != UINT64_MAX && node->fpn - offset != start))
            goto unavailable;
        start = node->fpn - offset;
        available[node->fpn] = 1;
    }
    if (start == UINT64_MAX) {
        for (i = 0; i < total; ++i) {
            run = available[i] ? run + 1 : 0;
            if (run == count) {
                start = i + 1 - count;
                break;
            }
        }
    }
    if (start > total - count || start + count - 1 > 0x1ffffffffULL)
        goto unavailable;
    for (i = 0; i < count; ++i)
        if (!available[start + i])
            goto unavailable;

    /* Move existing list nodes only after validating the complete run. */
    link = &mp->free_fp_list;
    while ((node = *link) != NULL) {
        if (node->fpn < start || node->fpn - start >= count) {
            link = &node->fp_next;
            continue;
        }
        *link = node->fp_next;
        node->fp_next = NULL;
        node->owner = owner;
        node->pgn = first_pgn + (node->fpn - start);
        node->pins = 0;
        if (mp->used_fp_tail)
            mp->used_fp_tail->fp_next = node;
        else
            mp->used_fp_list = node;
        mp->used_fp_tail = node;
    }
    *first_fpn = start;
    free(available);
    MEMPHY_unlock(mp);
    return 0;

unavailable:
    free(available);
    MEMPHY_unlock(mp);
    return -1;
}

int MEMPHY_dump(struct memphy_struct *mp)
{
    addr_t free_count = 0, used_count = 0;
    struct framephy_struct *node;
    if (mp == NULL)
        return -1;

    if (MEMPHY_lock(mp) != 0)
        return -1;
    for (node = mp->free_fp_list; node != NULL; node = node->fp_next)
        ++free_count;
    for (node = mp->used_fp_list; node != NULL; node = node->fp_next)
        ++used_count;
    printf("MEMPHY size=%llu bytes, frames: free=%llu used=%llu\n",
           (unsigned long long)mp->maxsz,
           (unsigned long long)free_count,
           (unsigned long long)used_count);
    MEMPHY_unlock(mp);
    return 0;
}

int init_memphy(struct memphy_struct *mp, addr_t max_size, int randomflg)
{
    if (mp == NULL)
        return -1;

    memset(mp, 0, sizeof(*mp));
    mp->lock_impl = malloc(sizeof(pthread_mutex_t));
    if (mp->lock_impl == NULL)
        return -1;
    if (pthread_mutex_init((pthread_mutex_t *)mp->lock_impl, NULL) != 0) {
        free(mp->lock_impl);
        mp->lock_impl = NULL;
        return -1;
    }
    mp->lock_initialized = 1;
    mp->maxsz = max_size;
    mp->rdmflg = randomflg ? 1 : 0;
    mp->cursor = 0;

    if (max_size == 0)
        return 0;

    if (max_size > (addr_t)SIZE_MAX) {
        (void)MEMPHY_destroy(mp);
        return -1;
    }
    mp->storage = (BYTE *)calloc((size_t)max_size, sizeof(BYTE));
    if (mp->storage == NULL)
        return -1;

    if (MEMPHY_format(mp, (int)PAGING_PAGESZ) != 0) {
        free(mp->storage);
        mp->storage = NULL;
        (void)MEMPHY_destroy(mp);
        return -1;
    }
    return 0;
}
