namespace KtdCam.ProjectIO;

/// <summary>
/// Giao diện lệnh có thể hoàn tác/làm lại (Undo/Redo) và hỗ trợ gộp lệnh liên tiếp.
/// </summary>
public interface IUndoableCommand
{
    string Description { get; }

    void Do();

    void Undo();

    /// <summary>
    /// Nếu lệnh tiếp theo cùng loại/mục tiêu (ví dụ chỉnh liên tục một tham số), trả về lệnh đã gộp; ngược lại trả về null.
    /// </summary>
    IUndoableCommand? TryMerge(IUndoableCommand next) => null;
}

/// <summary>
/// Ngăn xếp Undo/Redo có giới hạn kích thước (mặc định 100 lệnh) và hỗ trợ gộp lệnh liên tiếp.
/// </summary>
public sealed class UndoStack
{
    private readonly int _maxCapacity;
    private readonly LinkedList<IUndoableCommand> _undoList = new();
    private readonly Stack<IUndoableCommand> _redoStack = new();

    public UndoStack(int maxCapacity = 100)
    {
        if (maxCapacity <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(maxCapacity), "Giới hạn lịch sử Undo phải lớn hơn 0.");
        }

        _maxCapacity = maxCapacity;
    }

    public int MaxCapacity => _maxCapacity;

    public int UndoCount => _undoList.Count;

    public int RedoCount => _redoStack.Count;

    public bool CanUndo => _undoList.Count > 0;

    public bool CanRedo => _redoStack.Count > 0;

    public string? NextUndoDescription => _undoList.Last?.Value.Description;

    public string? NextRedoDescription => _redoStack.Count > 0 ? _redoStack.Peek().Description : null;

    public event EventHandler? StateChanged;

    public void Execute(IUndoableCommand command)
    {
        ArgumentNullException.ThrowIfNull(command);

        command.Do();
        _redoStack.Clear();

        if (_undoList.Last is not null)
        {
            var merged = _undoList.Last.Value.TryMerge(command);
            if (merged is not null)
            {
                _undoList.Last.Value = merged;
                StateChanged?.Invoke(this, EventArgs.Empty);
                return;
            }
        }

        _undoList.AddLast(command);
        while (_undoList.Count > _maxCapacity)
        {
            _undoList.RemoveFirst();
        }

        StateChanged?.Invoke(this, EventArgs.Empty);
    }

    public bool Undo()
    {
        if (_undoList.Last is null)
        {
            return false;
        }

        var cmd = _undoList.Last.Value;
        _undoList.RemoveLast();
        cmd.Undo();
        _redoStack.Push(cmd);
        StateChanged?.Invoke(this, EventArgs.Empty);
        return true;
    }

    public bool Redo()
    {
        if (_redoStack.Count == 0)
        {
            return false;
        }

        var cmd = _redoStack.Pop();
        cmd.Do();
        _undoList.AddLast(cmd);
        while (_undoList.Count > _maxCapacity)
        {
            _undoList.RemoveFirst();
        }

        StateChanged?.Invoke(this, EventArgs.Empty);
        return true;
    }

    public void Clear()
    {
        _undoList.Clear();
        _redoStack.Clear();
        StateChanged?.Invoke(this, EventArgs.Empty);
    }
}

/// <summary>
/// Lệnh chỉnh giá trị đơn giản hỗ trợ gộp theo MergeKey (tiện dùng cho PropertyPanel UI).
/// </summary>
public sealed class PropertyChangeCommand<T> : IUndoableCommand
{
    private readonly Action<T> _apply;
    private readonly T _oldValue;
    private readonly T _newValue;
    private readonly string? _mergeKey;

    public PropertyChangeCommand(string description, T oldValue, T newValue, Action<T> apply, string? mergeKey = null)
    {
        Description = description;
        _oldValue = oldValue;
        _newValue = newValue;
        _apply = apply;
        _mergeKey = mergeKey;
    }

    public string Description { get; }

    public void Do() => _apply(_newValue);

    public void Undo() => _apply(_oldValue);

    public IUndoableCommand? TryMerge(IUndoableCommand next)
    {
        if (_mergeKey is not null &&
            next is PropertyChangeCommand<T> other &&
            string.Equals(_mergeKey, other._mergeKey, StringComparison.Ordinal))
        {
            return new PropertyChangeCommand<T>(other.Description, _oldValue, other._newValue, _apply, _mergeKey);
        }

        return null;
    }
}
