//=======================================================================
// ColliderPairState.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using SwiftCollections;

namespace Gravitas.Colliders;

/// <summary>
/// Tracks active collision pairs and pair holders for one collider.
/// </summary>
internal struct ColliderPairState<TPair>
    where TPair : class
{
    // Both directions are usable from the first contact, even if this collider
    // changes roles. Only the direction that outgrows the small buffer migrates.
    private const int Slots = 8;
    private const int SmallLimit = 6;
    private const int FirstGrowth = 32;

    private struct Link
    {
        public TPair? Pair;
        public int OtherId;
        public int HolderId;
    }

    private sealed class Storage
    {
        public Link[] Links = new Link[Slots];
        public SwiftDictionary<int, TPair>? Pairs;
        public SwiftHashSet<int>? Holders;
    }

    private Storage? _storage;
    private byte _ownedMask, _holderMask;
    private byte _ownedCount, _holderCount;

    /// <summary>Reuses compact pair links within one physics service.</summary>
    internal sealed class Pool
    {
        // Match the initial spatial collider-ID reservation. A fixed limit
        // avoids growth on registration or teardown. Excess buffers stay
        // on the retired collider, as do promoted tables with their own probes.
        private readonly SwiftStack<Storage> _available = new(256);

        internal void Clear() => _available.Clear();

        internal void Rent(ref ColliderPairState<TPair> state)
        {
            if (_available.Count > 0)
                state._storage = _available.Pop();
        }

        internal void Return(ref ColliderPairState<TPair> state)
        {
            if (state._storage is { Pairs: null, Holders: null } && _available.Count < _available.Capacity)
            {
                _available.Push(state._storage);
                state._storage = null;
            }
        }
    }

    public int CollisionPairCount => _storage?.Pairs?.Count ?? _ownedCount;

    public int CollisionPairHolderCount => _storage?.Holders?.Count ?? _holderCount;

    // -1 means no partner. Null requires an ordinary pair lookup. Never scan
    // a promoted table here: even one remaining entry can be far into it.
    public int? SinglePartnerId
    {
        get
        {
            if (_storage == null)
                return -1;
            if (_storage.Pairs != null || _storage.Holders != null || _ownedCount + _holderCount > 1)
                return null;

            int mask = _ownedMask | _holderMask;
            if (mask == 0)
                return -1;

            ref Link link = ref _storage.Links[FirstSlot(mask)];
            return _ownedMask != 0 ? link.OtherId : link.HolderId;
        }
    }

    public bool TryGetCollisionPair(int otherId, out TPair? collisionPair)
    {
        if (_storage?.Pairs is { } pairs)
            return pairs.TryGetValue(otherId, out collisionPair);

        int slot = Find(otherId, _ownedMask, holder: false);
        collisionPair = slot < 0 ? null : _storage!.Links[slot].Pair;
        return collisionPair != null;
    }

    public bool TryAddCollisionPair(int otherId, TPair collisionPair, Pool? pool = null)
    {
        Storage storage = GetStorage(pool);
        if (storage.Pairs != null)
            return storage.Pairs.Add(otherId, collisionPair);

        if (_ownedCount == SmallLimit)
        {
            storage.Pairs = new(FirstGrowth);
            foreach (ref Link link in storage.Links.AsSpan())
            {
                if (link.Pair == null)
                    continue;
                storage.Pairs.Add(link.OtherId, link.Pair);
                link.Pair = null;
            }
            if (storage.Holders != null)
                storage.Links = Array.Empty<Link>();
            _ownedMask = _ownedCount = 0;
            return storage.Pairs.Add(otherId, collisionPair);
        }

        if (Find(otherId, _ownedMask, holder: false) >= 0)
            return false;

        int slot = Reserve(otherId, ref _ownedMask);
        storage.Links[slot].OtherId = otherId;
        storage.Links[slot].Pair = collisionPair;
        _ownedCount++;
        return true;
    }

    public bool TryRemoveCollisionPair(int otherId, out TPair? collisionPair)
    {
        if (_storage?.Pairs is { } pairs)
        {
            if (!pairs.TryGetValue(otherId, out collisionPair))
                return false;

            return pairs.Remove(otherId);
        }

        int slot = Find(otherId, _ownedMask, holder: false);
        if (slot < 0)
        {
            collisionPair = null;
            return false;
        }

        ref Link link = ref _storage!.Links[slot];
        collisionPair = link.Pair;
        link.Pair = null;
        _ownedMask ^= (byte)(1 << slot);
        _ownedCount--;
        return true;
    }

    public bool TryAddCollisionPairHolder(int otherId, Pool? pool = null)
    {
        Storage storage = GetStorage(pool);
        if (storage.Holders != null)
            return storage.Holders.Add(otherId);

        if (_holderCount == SmallLimit)
        {
            storage.Holders = new(FirstGrowth);
            for (int i = 0; i < Slots; i++)
                if ((_holderMask & (1 << i)) != 0)
                    storage.Holders.Add(storage.Links[i].HolderId);

            if (storage.Pairs != null)
                storage.Links = Array.Empty<Link>();
            _holderMask = _holderCount = 0;
            return storage.Holders.Add(otherId);
        }

        if (Find(otherId, _holderMask, holder: true) >= 0)
            return false;

        int slot = Reserve(otherId, ref _holderMask);
        storage.Links[slot].HolderId = otherId;
        _holderCount++;
        return true;
    }

    public bool TryRemoveCollisionPairHolder(int otherId)
    {
        if (_storage?.Holders is { } holders)
            return holders.Remove(otherId);

        int slot = Find(otherId, _holderMask, holder: true);
        if (slot < 0)
            return false;

        _holderMask ^= (byte)(1 << slot);
        _holderCount--;
        return true;
    }

    private Storage GetStorage(Pool? pool)
    {
        if (_storage == null)
            pool?.Rent(ref this);
        return _storage ??= new();
    }

    public void Clear(Pool? pool = null)
    {
        _storage?.Pairs?.Clear();
        _storage?.Holders?.Clear();
        if (_ownedMask != 0)
            Array.Clear(_storage!.Links, 0, Slots);
        _ownedMask = _holderMask = _ownedCount = _holderCount = 0;

        pool?.Return(ref this);
    }

    private int Find(int id, int mask, bool holder)
    {
        for (int slot = 0; mask != 0; slot++, mask >>= 1)
        {
            if ((mask & 1) == 0)
                continue;

            ref Link link = ref _storage!.Links[slot];
            if ((holder ? link.HolderId : link.OtherId) == id)
                return slot;
        }
        return -1;
    }

    // Separation callbacks follow SwiftDictionary and SwiftHashSet slot order.
    // Match their initial int probes (low bits, cumulative square steps) and
    // grow before duplicate checks, reinserting in ascending slot order.
    private static int Reserve(int id, ref byte mask)
    {
        int slot = id & (Slots - 1);
        for (int step = 1; (mask & (1 << slot)) != 0; step++)
            slot = (slot + step * step) & (Slots - 1);

        mask |= (byte)(1 << slot);
        return slot;
    }

    private static int FirstSlot(int mask)
    {
        int slot = 0;
        while ((mask & (1 << slot)) == 0)
            slot++;
        return slot;
    }

    public Cursor Read() => new(this);

    // Consume before mutating the collider. Services snapshot pair lifetimes
    // before dispatching any callbacks that could remove or reuse a pair.
    internal struct Cursor
    {
        private readonly Storage? _storage;
        private int _owned, _holders;
        private SwiftDictionary<int, TPair>.SwiftDictionaryEnumerator _pairs;
        private SwiftHashSet<int>.SwiftHashSetEnumerator _ids;

        internal Cursor(in ColliderPairState<TPair> state)
        {
            _storage = state._storage;
            _owned = state._ownedMask;
            _holders = state._holderMask;
            _pairs = _storage?.Pairs?.GetEnumerator() ?? default;
            _ids = _storage?.Holders?.GetEnumerator() ?? default;
        }

        public TPair? NextOwned()
        {
            if (_storage?.Pairs != null)
                return _pairs.MoveNext() ? _pairs.Current.Value : null;

            return _owned == 0 ? null : _storage!.Links[Take(ref _owned)].Pair;
        }

        public int? NextHolder()
        {
            if (_storage?.Holders != null)
                return _ids.MoveNext() ? _ids.Current : null;

            return _holders == 0 ? null : _storage!.Links[Take(ref _holders)].HolderId;
        }

        private static int Take(ref int mask)
        {
            int slot = FirstSlot(mask);
            mask &= mask - 1;
            return slot;
        }
    }
}
