// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "scheduler.h"

#include "core.h"
#include "platform.h"

#include "box2d/base.h"
#include "box2d/constants.h"

#include <stdio.h>
#include <string.h>

#define B2_SCHEDULER_SPIN_MILLISECONDS 0.05f

enum b2SchedulerTaskStatus
{
	b2_schedulerFree = 0,
	b2_schedulerPending = 1,
	b2_schedulerClaimed = 2,
	b2_schedulerComplete = 3,
};

typedef struct b2SchedulerTask
{
	b2TaskCallback* callback;
	void* taskContext;
	b2AtomicInt status;
} b2SchedulerTask;

typedef struct b2SchedulerWorkerContext
{
	struct b2Scheduler* scheduler;
	int threadIndex;
} b2SchedulerWorkerContext;

typedef struct b2Scheduler
{
	b2Thread* threads[B2_MAX_WORKERS];
	b2SchedulerWorkerContext workerContexts[B2_MAX_WORKERS];

	// total workers including main thread
	int workerCount;

	// threads created = workerCount - 1
	int threadCount;

	b2SchedulerTask tasks[B2_MAX_TASKS];
	b2AtomicInt nextSlot;

	b2Semaphore* taskSemaphore;
	b2AtomicInt sleeperCount;
	b2AtomicInt shutdown;

#if defined( __EMSCRIPTEN__ )
	// WeedJS E-255: the turns a spin took to reach its deadline when last measured (0: not yet), and the spins since.
	b2AtomicInt spinTurns;
	b2AtomicInt spinCount;
#endif
	// WeedJS E-298: 1 while a world step runs: a worker with nothing to do spins instead of sleeping.
	b2AtomicInt stepping;

	// WeedJS E-493: the tasks enqueued and not yet claimed. The spinning workers poll this one word instead of every
	// task's status (12-byte slots, about five a cache line, up to B2_MAX_TASKS), on a cache line of its own so the
	// enqueue's other writes and the tasks' status changes do not move it.
	char pendingPadBefore[64];
	b2AtomicInt pendingCount;
	char pendingPadAfter[64 - sizeof( b2AtomicInt )];
} b2Scheduler;

// E-493: true while a task is enqueued and unclaimed. The enqueue counts a task before it publishes it as pending, so a
// worker that reads 0 here and goes to sleep is woken by that enqueue's semaphore signal, as before.
static bool b2SchedulerHasPending( b2Scheduler* scheduler )
{
	return b2AtomicLoadInt( &scheduler->pendingCount ) > 0;
}

#if defined( __EMSCRIPTEN__ )
// WeedJS E-255. Under Emscripten each clock read is a call out to JavaScript that returns a heap number: reading it every
// 64th turn was still about 460 calls a frame in a busy scene. A spin that is measured (the first ones, then one in 256)
// reads the clock as before and records how many turns reached the deadline; the others spin that many turns and read no
// clock. The deadline is a wait budget, not a promise: a spin a little long or short only moves when a thread sleeps.
#define B2_SCHEDULER_MEASURE_EVERY 256

static bool b2SchedulerSpin( b2Scheduler* scheduler )
{
	int turns = b2AtomicLoadInt( &scheduler->spinTurns );
	int count = b2AtomicFetchAddInt( &scheduler->spinCount, 1 );
	if ( turns > 0 && ( count & ( B2_SCHEDULER_MEASURE_EVERY - 1 ) ) != 0 )
	{
		for ( int spin = 0; spin < turns; ++spin )
		{
			if ( b2SchedulerHasPending( scheduler ) || b2AtomicLoadInt( &scheduler->shutdown ) != 0 )
			{
				return true;
			}
		}
		return false;
	}

	uint64_t ticks = b2GetTicks();
	for ( unsigned spin = 1;; ++spin )
	{
		if ( b2SchedulerHasPending( scheduler ) || b2AtomicLoadInt( &scheduler->shutdown ) != 0 )
		{
			return true;
		}

		if ( ( spin & 63u ) != 0 )
		{
			continue;
		}

		if ( b2GetMilliseconds( ticks ) >= B2_SCHEDULER_SPIN_MILLISECONDS )
		{
			b2AtomicStoreInt( &scheduler->spinTurns, (int)spin );
			return false;
		}
	}
}
#else
static bool b2SchedulerSpin( b2Scheduler* scheduler )
{
	uint64_t ticks = b2GetTicks();
	for ( unsigned spin = 1;; ++spin )
	{
		if ( b2SchedulerHasPending( scheduler ) || b2AtomicLoadInt( &scheduler->shutdown ) != 0 )
		{
			return true;
		}

#if defined( __EMSCRIPTEN__ )
		// Under Emscripten the clock is an import call and b2Pause is empty, so reading it every
		// spin made the wait mostly clock calls. Every 64th spin still ends it near the deadline.
		if ( ( spin & 63u ) != 0 )
		{
			continue;
		}
#endif
		if ( b2GetMilliseconds( ticks ) >= B2_SCHEDULER_SPIN_MILLISECONDS )
		{
			return false;
		}

		for ( int i = 0; i < 8; ++i )
		{
			b2Pause();
		}
	}
}

#endif

static bool b2SchedulerTakeSleeper( b2Scheduler* scheduler )
{
	int sleeperCount = b2AtomicLoadInt( &scheduler->sleeperCount );
	while ( sleeperCount > 0 )
	{
		if ( b2AtomicCompareExchangeInt( &scheduler->sleeperCount, sleeperCount, sleeperCount - 1 ) )
		{
			return true;
		}

		sleeperCount = b2AtomicLoadInt( &scheduler->sleeperCount );
	}

	return false;
}

// Try to claim and execute one pending task.
// Returns true if work was performed, false otherwise.
static bool b2SchedulerExecuteOne( b2Scheduler* scheduler )
{
	// E-493: nothing pending, nothing to scan (the main thread calls this in a loop while it waits on a task).
	if ( b2AtomicLoadInt( &scheduler->pendingCount ) <= 0 )
	{
		return false;
	}

	int taskCount = b2AtomicLoadInt( &scheduler->nextSlot );
	for ( int t = 0; t < taskCount; ++t )
	{
		b2SchedulerTask* task = scheduler->tasks + t;
		if ( b2AtomicLoadInt( &task->status ) != b2_schedulerPending )
		{
			continue;
		}

		if ( b2AtomicCompareExchangeInt( &task->status, b2_schedulerPending, b2_schedulerClaimed ) == false )
		{
			continue;
		}

		// E-493: claimed, no longer pending.
		b2AtomicFetchAddInt( &scheduler->pendingCount, -1 );

		task->callback( task->taskContext );

		b2AtomicStoreInt( &task->status, b2_schedulerComplete );
		return true;
	}

	return false;
}

// Background worker thread entry point.
static void b2SchedulerWorkerMain( void* context )
{
	b2SchedulerWorkerContext* workerContext = context;
	b2Scheduler* scheduler = workerContext->scheduler;

	while ( true )
	{
		// Claim and execute all available work
		while ( b2SchedulerExecuteOne( scheduler ) )
		{
		}

		if ( b2AtomicLoadInt( &scheduler->shutdown ) != 0 )
		{
			break;
		}

		if ( b2SchedulerSpin( scheduler ) )
		{
			continue;
		}

		// WeedJS E-298: inside a world step, a worker that sleeps misses the next phase. Waking one from a futex
		// (Atomics.wait in the browser) took up to ~1.5 ms on Windows, longer than most of a step's phases, so the
		// calling thread ran them nearly alone (ballsHeavy: 42 % of its time in solver blocks against 16 % on each
		// worker, which slept 63 % in _do_futex_wait). Between steps the workers sleep as before.
		if ( b2AtomicLoadInt( &scheduler->stepping ) != 0 )
		{
			continue;
		}

		b2AtomicFetchAddInt( &scheduler->sleeperCount, 1 );

		if ( b2SchedulerHasPending( scheduler ) || b2AtomicLoadInt( &scheduler->shutdown ) != 0 )
		{
			b2SchedulerTakeSleeper( scheduler );
			continue;
		}

		b2WaitSemaphore( scheduler->taskSemaphore );
	}
}

b2Scheduler* b2CreateScheduler( int workerCount )
{
	B2_ASSERT( 0 < workerCount && workerCount <= B2_MAX_WORKERS );

	b2Scheduler* scheduler = b2Alloc( sizeof( b2Scheduler ) );
	memset( scheduler, 0, sizeof( b2Scheduler ) );

	scheduler->workerCount = workerCount;
	int threadCount = workerCount - 1;
	scheduler->threadCount = threadCount;
	scheduler->taskSemaphore = b2CreateSemaphore( 0 );
	b2AtomicStoreInt( &scheduler->sleeperCount, 0 );
	b2AtomicStoreInt( &scheduler->shutdown, 0 );
	b2AtomicStoreInt( &scheduler->nextSlot, 0 );
	b2AtomicStoreInt( &scheduler->stepping, 0 );
	b2AtomicStoreInt( &scheduler->pendingCount, 0 );
#if defined( __EMSCRIPTEN__ )
	b2AtomicStoreInt( &scheduler->spinTurns, 0 );
	b2AtomicStoreInt( &scheduler->spinCount, 0 );
#endif

	// Background threads use indices 1..workerCount-1.
	// Main thread uses index 0.
	for ( int i = 0; i < threadCount; ++i )
	{
		scheduler->workerContexts[i].scheduler = scheduler;
		scheduler->workerContexts[i].threadIndex = i + 1;

		char name[16];
		snprintf( name, sizeof( name ), "box2d_worker_%02d", i + 1 );
		scheduler->threads[i] = b2CreateThread( b2SchedulerWorkerMain, scheduler->workerContexts + i, name );
	}

	return scheduler;
}

void b2DestroyScheduler( b2Scheduler* scheduler )
{
	b2AtomicStoreInt( &scheduler->shutdown, 1 );

	// Wake all background threads so they see the shutdown flag
	for ( int i = 0; i < scheduler->threadCount; ++i )
	{
		b2SignalSemaphore( scheduler->taskSemaphore );
	}

	for ( int i = 0; i < scheduler->threadCount; ++i )
	{
		b2JoinThread( scheduler->threads[i] );
		scheduler->threads[i] = NULL;
	}

	b2DestroySemaphore( scheduler->taskSemaphore );
	b2Free( scheduler, sizeof( b2Scheduler ) );
}

void b2ResetScheduler( b2Scheduler* scheduler )
{
	// E-493: every task of the step was claimed (and finished) before the reset.
	B2_ASSERT( b2AtomicLoadInt( &scheduler->pendingCount ) == 0 );
	b2AtomicStoreInt( &scheduler->nextSlot, 0 );
}

void b2SchedulerSetStepping( b2Scheduler* scheduler, int stepping )
{
	b2AtomicStoreInt( &scheduler->stepping, stepping );
}

void* b2SchedulerEnqueueTask( b2TaskCallback* task, void* taskContext, void* userContext )
{
	b2Scheduler* scheduler = userContext;

	int slot = b2AtomicFetchAddInt( &scheduler->nextSlot, 1 );
	B2_ASSERT( slot < B2_MAX_TASKS );

	b2SchedulerTask* schedulerTask = scheduler->tasks + slot;
	schedulerTask->callback = task;
	schedulerTask->taskContext = taskContext;

	// E-493: counted before it is published, so a worker that saw no pending task is woken below.
	b2AtomicFetchAddInt( &scheduler->pendingCount, 1 );

	// Memory fence: status must be published after callback and context are written
	b2AtomicStoreInt( &schedulerTask->status, b2_schedulerPending );

	// One wake per enqueue is enough: at most one worker picks up each task.
	if ( b2SchedulerTakeSleeper( scheduler ) )
	{
		b2SignalSemaphore( scheduler->taskSemaphore );
	}

	return schedulerTask;
}

void b2SchedulerFinishTask( void* userTask, void* userContext )
{
	if ( userTask == NULL )
	{
		return;
	}

	b2Scheduler* scheduler = userContext;
	b2SchedulerTask* waitTask = userTask;

	// Main thread helps execute any available work while waiting for the
	// target task to complete. This keeps the main thread from idling when
	// background threads are busy on other tasks from the same phase.
	while ( b2AtomicLoadInt( &waitTask->status ) != b2_schedulerComplete )
	{
		if ( b2SchedulerExecuteOne( scheduler ) == false )
		{
			b2Yield();
		}
	}
}
