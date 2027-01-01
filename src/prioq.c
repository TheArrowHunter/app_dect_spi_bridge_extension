/*
 * prioq.c -- SPI RX -> DECT TX queue with one FIFO per VLAN priority (PCP).
 *
 * DECT TX is the bottleneck of the bridge (one burst per cycle), so frames
 * wait here. build_tx_pdu() in dect.c always takes the oldest frame of the
 * highest non-empty PCP (strict priority). When the frame pool is exhausted,
 * a new frame may evict the newest queued frame of the lowest PCP below its
 * own, so high-priority traffic is not dropped behind low-priority backlog.
 *
 * Producer: spi.c (spi_slave_thread). Consumer: dect.c (tx_thread).
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "bridge.h"

LOG_MODULE_REGISTER(prioq, LOG_LEVEL_INF);

/* Each class can hold every frame of the pool, so a put never overflows a
 * ring: the pool is the only limit.
 */
struct prio_ring
{
	struct bridge_frame *buf[FRAME_POOL_COUNT];
	uint8_t head;
	uint8_t count;
};

static struct prio_ring rings[BRIDGE_NUM_PCP];
static uint32_t depth_total;
static struct k_spinlock lock;

static struct
{
	uint32_t in[BRIDGE_NUM_PCP];	  /* frames queued */
	uint32_t evicted[BRIDGE_NUM_PCP]; /* queued frames replaced by a higher PCP */
	uint32_t depth_max;				  /* most frames queued at once */
} pstats;

static void ring_push(struct prio_ring *r, struct bridge_frame *frame)
{
	r->buf[(r->head + r->count) % FRAME_POOL_COUNT] = frame;
	r->count++;
}

static struct bridge_frame *ring_pop_oldest(struct prio_ring *r)
{
	struct bridge_frame *frame = r->buf[r->head];

	r->head = (r->head + 1) % FRAME_POOL_COUNT;
	r->count--;
	return frame;
}

static struct bridge_frame *ring_pop_newest(struct prio_ring *r)
{
	r->count--;
	return r->buf[(r->head + r->count) % FRAME_POOL_COUNT];
}

/* Caller holds the lock. */
static void put_locked(struct bridge_frame *frame, uint8_t pcp)
{
	ring_push(&rings[pcp], frame);
	depth_total++;
	pstats.in[pcp]++;
	pstats.depth_max = MAX(pstats.depth_max, depth_total);
}

void bridge_prioq_put(struct bridge_frame *frame, uint8_t pcp)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	__ASSERT(rings[pcp].count < FRAME_POOL_COUNT, "more frames queued than the pool holds");
	put_locked(frame, pcp);
	k_spin_unlock(&lock, key);
}

struct bridge_frame *bridge_prioq_replace_lower(struct bridge_frame *frame, uint8_t pcp)
{
	struct bridge_frame *victim = NULL;
	k_spinlock_key_t key = k_spin_lock(&lock);

	for (uint8_t c = 0; c < pcp; c++)
	{
		if (rings[c].count > 0)
		{
			victim = ring_pop_newest(&rings[c]);
			depth_total--;
			pstats.evicted[c]++;
			put_locked(frame, pcp);
			break;
		}
	}

	k_spin_unlock(&lock, key);
	return victim;
}

struct bridge_frame *bridge_prioq_get(void)
{
	struct bridge_frame *frame = NULL;
	k_spinlock_key_t key = k_spin_lock(&lock);

	for (int c = BRIDGE_NUM_PCP - 1; c >= 0; c--)
	{
		if (rings[c].count > 0)
		{
			frame = ring_pop_oldest(&rings[c]);
			depth_total--;
			break;
		}
	}

	k_spin_unlock(&lock, key);
	return frame;
}

void bridge_prioq_log_stats(void)
{
	uint32_t in[BRIDGE_NUM_PCP], ev[BRIDGE_NUM_PCP], depth[BRIDGE_NUM_PCP];
	uint32_t depth_max;
	k_spinlock_key_t key = k_spin_lock(&lock);

	for (int c = 0; c < BRIDGE_NUM_PCP; c++)
	{
		in[c] = pstats.in[c];
		ev[c] = pstats.evicted[c];
		depth[c] = rings[c].count;
	}
	depth_max = pstats.depth_max;
	k_spin_unlock(&lock, key);

	/* Counters are cumulative since boot, index = PCP 0..7. */
	LOG_INF("  prio in   %u %u %u %u %u %u %u %u | depth max %u",
			in[0], in[1], in[2], in[3], in[4], in[5], in[6], in[7], depth_max);
	LOG_INF("  prio evic %u %u %u %u %u %u %u %u | now %u %u %u %u %u %u %u %u",
			ev[0], ev[1], ev[2], ev[3], ev[4], ev[5], ev[6], ev[7],
			depth[0], depth[1], depth[2], depth[3], depth[4], depth[5], depth[6], depth[7]);
}
