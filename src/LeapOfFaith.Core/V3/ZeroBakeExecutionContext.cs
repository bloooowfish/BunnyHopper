using System;
using System.Threading;

namespace LeapOfFaith.Core.V3;

/// <summary>
/// Tracks whether the current async execution flow is a live in-game background worker
/// so parallel V3 build/solve loops leave CPU headroom and run below normal priority
/// without affecting offline CLI throughput.
/// </summary>
public static class ZeroBakeExecutionContext
{
    private static readonly AsyncLocal<bool> s_isLiveBackground = new();

    public static bool IsLiveBackground => s_isLiveBackground.Value;

    public static int GetLiveMaxDegreeOfParallelism()
    {
        int cores = Environment.ProcessorCount;
        if (cores >= 8)
            return Math.Clamp(cores / 2, 2, cores - 4);
        if (cores >= 5)
            return Math.Max(2, cores - 3);
        return Math.Max(1, cores / 2);
    }

    public static LiveBackgroundScope EnterLiveBackgroundScope() => new();

    public static LowPriorityThreadScope LowerCurrentThreadIfLiveBackground() =>
        s_isLiveBackground.Value ? new LowPriorityThreadScope(active: true) : default;

    public readonly struct LiveBackgroundScope : IDisposable
    {
        private readonly bool _prevFlag;
        private readonly LowPriorityThreadScope _priorityScope;

        public LiveBackgroundScope()
        {
            _prevFlag = s_isLiveBackground.Value;
            s_isLiveBackground.Value = true;
            _priorityScope = new LowPriorityThreadScope(active: true);
        }

        public void Dispose()
        {
            _priorityScope.Dispose();
            s_isLiveBackground.Value = _prevFlag;
        }
    }

    public readonly struct LowPriorityThreadScope : IDisposable
    {
        private readonly bool _changed;
        private readonly ThreadPriority _prevPriority;

        internal LowPriorityThreadScope(bool active)
        {
            _changed = false;
            _prevPriority = ThreadPriority.Normal;
            if (!active)
                return;

            try
            {
                var current = Thread.CurrentThread;
                var prev = current.Priority;
                if (prev > ThreadPriority.BelowNormal)
                {
                    current.Priority = ThreadPriority.BelowNormal;
                    _prevPriority = prev;
                    _changed = true;
                }
            }
            catch
            {
                // Platform may disallow changing thread priority.
            }
        }

        public void Dispose()
        {
            if (!_changed)
                return;

            try
            {
                Thread.CurrentThread.Priority = _prevPriority;
            }
            catch
            {
                // Best-effort restore on ThreadPool worker exit.
            }
        }
    }
}
