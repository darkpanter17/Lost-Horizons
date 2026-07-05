#define MC_THREADING

using UnityEngine;
using System;
using System.Threading;
using System.Collections;
using System.Collections.Generic;

public class SurfExtractorCpuMC : IVxSurfExtractor
{
	// Per-worker meshing context so several chunks can be extracted in parallel.
	class WorkerContext
	{
		public readonly MarchingCubesSW _mc = new MarchingCubesSW();
		public readonly byte[] _chunkDataBuffer = new byte[VoxelTerrainConstants.VOXEL_ARRAY_LENGTH_VT];
	}

	const int c_maxWorkers = 6;

	bool _bThreadOn;
	Thread[] _threadsMC = null;
	AutoResetEvent _wakeEvent;
	int _nReqsInProcess;

	Dictionary<int,IVxSurfExtractReq> _reqList;
	List<int> _invalidKeys;
	List<IVxSurfExtractReq> _reqFinishedList;
	WorkerContext _mainCtx;	// used by the non-threaded path

	static int WorkerCount{
		get{
			int n = SystemInfo.processorCount - 2;
			if(n < 1)				n = 1;
			if(n > c_maxWorkers)	n = c_maxWorkers;
			return n;
		}
	}

	// Must be called with _reqList locked. Picks the highest priority (lowest lod)
	// valid request and copies its volume data into the worker's buffer.
	IVxSurfExtractReq PickReqToProceed(WorkerContext ctx){
		if(_reqList.Count == 0)			return null;

		// Remove those out of date and find the best candidate in a single pass.
		_invalidKeys.Clear();
		int bestKey = 0;
		int bestPriority = int.MaxValue;
		IVxSurfExtractReq bestReq = null;
		foreach(KeyValuePair<int, IVxSurfExtractReq> pair in _reqList)
		{
			if(pair.Value.IsInvalid)
			{
				_invalidKeys.Add(pair.Key);
			}
			else if(pair.Value.Priority < bestPriority)
			{
				bestPriority = pair.Value.Priority;
				bestKey = pair.Key;
				bestReq = pair.Value;
			}
		}
		for(int i = 0; i < _invalidKeys.Count; i++)
		{
			_reqList.Remove(_invalidKeys[i]);
		}

		if(bestReq != null)
		{
			Array.Copy(bestReq.VolumeData, ctx._chunkDataBuffer, ctx._chunkDataBuffer.Length);
			_reqList.Remove(bestKey);
		}
		return bestReq;
	}
	
	// interfaces
	public bool IsIdle{		get{	return _reqList.Count == 0 && _nReqsInProcess == 0;	}	}
	public bool IsAllClear{	get{	return _reqList.Count == 0 && _nReqsInProcess == 0 && _reqFinishedList.Count == 0;	}	}
	public bool Pause{		get;set;}
	
	public void Init(){
		_reqList = new Dictionary<int,IVxSurfExtractReq>();
		_invalidKeys = new List<int>();
		_reqFinishedList = new List<IVxSurfExtractReq>();
		_nReqsInProcess = 0;
		Pause = false;

#if MC_THREADING
		_wakeEvent = new AutoResetEvent(false);
		StartThreads();
#else
		_mainCtx = new WorkerContext();
#endif
	}
	void StartThreads()
	{
		_bThreadOn = true;
		int nWorkers = WorkerCount;
		_threadsMC = new Thread[nWorkers];
		for(int i = 0; i < nWorkers; i++)
		{
			_threadsMC[i] = new Thread(new ThreadStart(ThreadExec));
			_threadsMC[i].IsBackground = true;
			_threadsMC[i].Start();
		}
	}
	void StopThreads()
	{
		_bThreadOn = false;
		if(_threadsMC == null)	return;
		_wakeEvent.Set();
		for(int i = 0; i < _threadsMC.Length; i++)
		{
			try{
				_threadsMC[i].Join();
			}
			catch{
				MonoBehaviour.print("[SurfMC_CPU]Thread stopped with exception");
			}
		}
		_threadsMC = null;
	}
	private void ThreadExec()
	{
		WorkerContext ctx = new WorkerContext();
		while(_bThreadOn)
		{
			bool bWorked = false;
			if(_reqList.Count > 0 && !Pause)
			{
				try{	bWorked = ExecOne(ctx);	}
				catch(Exception e){
					Debug.LogError("[SurfMC_CPU]Error in thread:"+System.Environment.NewLine+e.ToString());
				}
			}
			if(!bWorked)
			{
				_wakeEvent.WaitOne(2);
			}
			else if(_reqList.Count > 0)
			{
				_wakeEvent.Set();	// there is more work: keep the other workers awake
			}
		}
		_wakeEvent.Set();	// propagate shutdown to the remaining workers
	}
	public void Exec(){
		if(_mainCtx == null)	_mainCtx = new WorkerContext();
		ExecOne(_mainCtx);
	}
	bool ExecOne(WorkerContext ctx){
		IVxSurfExtractReq reqToProceed;
		lock(_reqList)
		{
			reqToProceed = PickReqToProceed(ctx);
			if(reqToProceed != null)
			{
				Interlocked.Increment(ref _nReqsInProcess);
			}
		}
		if(reqToProceed == null)			return false;

		try
		{
			ctx._mc.setInputChunkData(ctx._chunkDataBuffer);
			ctx._mc.Rebuild();

			SurfExtractReqMC req = reqToProceed as SurfExtractReqMC;
			int chunkTotalVerts = ctx._mc.VertexList.Count;
			if(chunkTotalVerts > 0)
			{
				req.FillOutData(ctx._mc.VertexList, ctx._mc.Norm01List, ctx._mc.Norm2tList, 0, chunkTotalVerts);
			}

			lock(_reqFinishedList)
				_reqFinishedList.Add(reqToProceed);
		}
		finally
		{
			Interlocked.Decrement(ref _nReqsInProcess);
		}
		return true;
	}
	private bool bNeedUpdateTrans = false;
	public int  OnFin()
	{
#if !MC_THREADING
		if(_reqList.Count > 0 && !Pause)
		{
			Exec();
		}
#endif	
		if(_reqFinishedList.Count == 0){
			if(bNeedUpdateTrans)
			{
				if(VFVoxelTerrain.self != null && VFVoxelTerrain.self.TransGoCreator.IsTransvoxelEnabled)
				{
					if(VFVoxelTerrain.self.TransGoCreator.PrepChunkList())
					{
						bNeedUpdateTrans = false;
					}
				}
			}
			return 0;
		}

		if(Monitor.TryEnter(_reqFinishedList))
		{
			int idx = 0;
			int nReq = _reqFinishedList.Count;
			for(;idx < nReq; idx++){
				_reqFinishedList[idx].OnReqFinished();
			}
			_reqFinishedList.Clear();
			Monitor.Exit(_reqFinishedList);
		}

		bNeedUpdateTrans = true;
		return _reqFinishedList.Count;
	}
	public void Reset(){
		lock(_reqList){
			_reqList.Clear();
		}
		Pause = false;
#if MC_THREADING
		// Wait for the in-flight requests to drain so a Reset behaves like a full restart.
		while(_nReqsInProcess > 0)
		{
			Thread.Sleep(1);
		}
		if(_threadsMC == null)
		{
			StartThreads();
			Debug.Log("[SurfMC_CPU]Thread Reset");
		}
#endif	
		lock(_reqFinishedList){
			_reqFinishedList.Clear();
		}
	}
	public void CleanUp()
	{
		lock(_reqList){
			_reqList.Clear();
		}
#if MC_THREADING
		StopThreads();
		Debug.Log("[SurfMC_CPU]Threads stopped");
#endif
		lock(_reqFinishedList){
			_reqFinishedList.Clear();
		}
	}
	public bool AddSurfExtractReq(IVxSurfExtractReq req){
		lock(_reqList){
			_reqList[req.Signature] = req;
		}
#if MC_THREADING
		if(_wakeEvent != null)
		{
			_wakeEvent.Set();
		}
#endif
		return true;
	}
}
