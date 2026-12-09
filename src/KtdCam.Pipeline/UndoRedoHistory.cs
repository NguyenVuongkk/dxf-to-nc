namespace KtdCam.Pipeline;

/// <summary>Lịch sử Undo/Redo theo ảnh chụp bất biến (record) — không cần lệnh đảo ngược. Có giới hạn số bước.</summary>
public sealed class UndoRedoHistory<T>(int capacity = 100)
{
    private readonly List<T> _undo = new();
    private readonly Stack<T> _redo = new();

    public bool CanUndo => _undo.Count > 0;
    public bool CanRedo => _redo.Count > 0;
    public int UndoCount => _undo.Count;

    /// <summary>Ghi lại trạng thái TRƯỚC khi thay đổi; xoá nhánh redo.</summary>
    public void Push(T before)
    {
        _undo.Add(before);
        if (_undo.Count > capacity) _undo.RemoveAt(0);
        _redo.Clear();
    }

    /// <summary>Trả trạng thái trước đó; <paramref name="current"/> được lưu cho Redo.</summary>
    public T Undo(T current)
    {
        if (_undo.Count == 0) throw new InvalidOperationException("Không còn bước để hoàn tác.");
        var prev = _undo[^1];
        _undo.RemoveAt(_undo.Count - 1);
        _redo.Push(current);
        return prev;
    }

    public T Redo(T current)
    {
        if (_redo.Count == 0) throw new InvalidOperationException("Không còn bước để làm lại.");
        var next = _redo.Pop();
        _undo.Add(current);
        return next;
    }

    public void Clear() { _undo.Clear(); _redo.Clear(); }
}
