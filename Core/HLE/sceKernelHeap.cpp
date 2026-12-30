#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "Common/Serialize/Serializer.h"
#include "Common/Serialize/SerializeFuncs.h"
#include "Common/StringUtils.h"
#include "Core/HLE/HLE.h"
#include "Core/HLE/ErrorCodes.h"
#include "Core/HLE/FunctionWrappers.h"
#include "Core/HLE/PopsBoot.h"
#include "Core/HLE/sceKernel.h"
#include "Core/HLE/sceKernelHeap.h"
#include "Core/HLE/sceKernelMemory.h"
#include "Core/MemMapHelpers.h"
#include "Core/Reporting.h"
#include "Core/Util/BlockAllocator.h"
#include "Core/HLE/SystemCtrl.h"

static const bool g_fromBottom = false;

// How sysmem.prx lays a heap out (the same in 3.52 and 6.61): the heap is a list of chunks, each a
// partition block. A chunk spends 0x20 bytes on its own headers (a list link, a free list header
// and an end marker), and every block in it 8 bytes on a header, after its size is rounded up to
// 8 (and to at least 8). Blocks are 8-byte units, so grain 8.
static const u32 KERNEL_HEAP_BLOCK_HEADER_SIZE = 8;
static const u32 KERNEL_HEAP_CHUNK_HEADER_SIZE = 0x18;
static const u32 KERNEL_HEAP_CHUNK_OVERHEAD = 0x20;
static const u32 KERNEL_HEAP_GRAIN = 8;

// Heap flag 1 makes the heap expandable: when no chunk has room, sysmem allocates another one from
// the partition, as large as the heap was created, or large enough for the request if that's more.
// Without it, the allocation fails.
static const int KERNEL_HEAP_FLAG_EXPANDABLE = 1;

// This object and the functions here are available for kernel code only, not game code.
// This differs from code like sceKernelMutex, which is available for games.
// This exists in PPSSPP mainly because certain game patches use these kernel modules.

// A chunk an expandable heap added to itself.
struct KernelHeapChunk {
	u32 address = 0;
	u32 size = 0;
	BlockAllocator alloc{ (int)KERNEL_HEAP_GRAIN };

	void DoState(PointerWrap &p) {
		Do(p, address);
		Do(p, size);
		Do(p, alloc);
	}
};

struct KernelHeap : public KernelObject {
	int uid = 0;
	int partitionId = 0;
	u32 size = 0;
	int flags = 0;
	u32 address = 0;
	std::string name;
	// The first chunk, at address.
	BlockAllocator alloc{ (int)KERNEL_HEAP_GRAIN };
	std::vector<std::unique_ptr<KernelHeapChunk>> extraChunks;

	static u32 GetMissingErrorCode() { return SCE_KERNEL_ERROR_UNKNOWN_UID; }
	static int GetStaticIDType() { return PPSSPP_KERNEL_TMID_Heap; }
	int GetIDType() const override { return PPSSPP_KERNEL_TMID_Heap; }
	const char *GetTypeName() override { return GetStaticTypeName(); }
	static const char *GetStaticTypeName() { return "Heap"; }

	void DoState(PointerWrap &p) override {
		Do(p, uid);
		Do(p, partitionId);
		Do(p, size);
		Do(p, flags);
		Do(p, address);
		Do(p, name);
		Do(p, alloc);

		// Older states have no section here, and no extra chunks.
		auto s = p.Section("KernelHeap", 0, 1);
		if (s < 1) {
			return;
		}
		int count = (int)extraChunks.size();
		Do(p, count);
		if (p.mode == PointerWrap::MODE_READ) {
			extraChunks.clear();
			if (count < 0 || (size_t)count > p.Remaining()) {
				p.SetError(PointerWrap::ERROR_FAILURE);
				return;
			}
			for (int i = 0; i < count; i++) {
				extraChunks.push_back(std::make_unique<KernelHeapChunk>());
			}
		}
		for (auto &chunk : extraChunks) {
			chunk->DoState(p);
		}
	}

	// Gives every extra chunk back to the partition.
	void FreeExtraChunks() {
		for (auto &chunk : extraChunks) {
			BlockAllocator *allocator = BlockAllocatorFromAddr(chunk->address);
			if (allocator) {
				allocator->Free(chunk->address);
			}
		}
		extraChunks.clear();
	}
};

KernelObject *__KernelHeapObject() {
	return new KernelHeap;
}

static int sceKernelCreateHeap(int partitionId, int size, int flags, const char *Name) {
	// Everything below is recorded by pspautotests sysmem/kernel/heap, which is the first test
	// this API has ever had - these used to be guesses.
	//
	// Only partitions 1-6 exist, and anything else is ILLEGAL_PARTITION rather than the
	// ILLEGAL_ARGUMENT this used to return. Note the test can't cover partition 5: creating a
	// heap in the volatile partition takes a real PSP down hard enough to need a reboot.
	if (partitionId < 1 || partitionId > 6)
		return hleLogWarning(Log::sceKernel, SCE_KERNEL_ERROR_ILLEGAL_PARTITION, "invalid partition %d", partitionId);

	BlockAllocator *allocator = BlockAllocatorFromID(partitionId);
	if (!allocator)
		return hleLogWarning(Log::sceKernel, SCE_KERNEL_ERROR_ILLEGAL_PARTITION, "invalid partition %d", partitionId);

	// A zero or negative size is refused outright, before anything is allocated.
	if (size <= 0)
		return hleLogWarning(Log::sceKernel, SCE_KERNEL_ERROR_HEAPBLOCK_ALLOC_FAILED, "invalid size %d", size);
	// A name is required, unlike most of the kernel object constructors.
	if (!Name)
		return hleLogWarning(Log::sceKernel, SCE_KERNEL_ERROR_ERROR, "invalid name");

	// sysmem rounds the size up to 8, and a chunk spends 0x20 of it on headers.
	const u32 heapSize = ((u32)size + 7) & ~7;

	// The test sweeps flags -1, 0, 1, 2, 3, 4, 0x100 and 0x1000 and every one of them creates a
	// heap. Only bit 0 (KERNEL_HEAP_FLAG_EXPANDABLE) changes anything we model.
	u32 allocSize = heapSize;
	u32 addr = allocator->Alloc(allocSize, g_fromBottom, StringFromFormat("KernelHeap/%s", Name).c_str());
	if (addr == (u32)-1) {
		return hleLogError(Log::sceKernel, SCE_KERNEL_ERROR_NO_MEMORY, "failed to allocate %d bytes of memory", size);
	}

	KernelHeap *heap = new KernelHeap();
	SceUID uid = kernelObjects.Create(heap);

	heap->partitionId = partitionId;
	heap->flags = flags;
	heap->name = Name;
	heap->size = heapSize;
	heap->address = addr;
	// A heap too small for its headers (sysmem accepts one) has no room for any block.
	const u32 usable = heapSize > KERNEL_HEAP_CHUNK_OVERHEAD ? heapSize - KERNEL_HEAP_CHUNK_OVERHEAD : 0;
	heap->alloc.Init(heap->address + KERNEL_HEAP_CHUNK_HEADER_SIZE, usable, true);
	heap->uid = uid;
	return hleLogInfo(Log::sceKernel, uid);
}

// size is the caller's, align 0 means any. Returns 0 on failure.
static u32 KernelHeapAlloc(KernelHeap *heap, u32 size, u32 align) {
	// There's 8 bytes at the end of every block, reserved. Don't let that wrap (sysmem/kernel/heap).
	if (size > 0xFFFFFF00) {
		return 0;
	}
	if (align < KERNEL_HEAP_GRAIN) {
		align = KERNEL_HEAP_GRAIN;
	}
	const u32 blockSize = ((std::max(size, KERNEL_HEAP_GRAIN) + KERNEL_HEAP_GRAIN - 1) & ~(KERNEL_HEAP_GRAIN - 1)) + KERNEL_HEAP_BLOCK_HEADER_SIZE;

	u32 memSize = blockSize;
	u32 addr = heap->alloc.AllocAligned(memSize, KERNEL_HEAP_GRAIN, align, true);
	if (addr != (u32)-1) {
		return addr;
	}
	for (auto &chunk : heap->extraChunks) {
		memSize = blockSize;
		addr = chunk->alloc.AllocAligned(memSize, KERNEL_HEAP_GRAIN, align, true);
		if (addr != (u32)-1) {
			return addr;
		}
	}

	if ((heap->flags & KERNEL_HEAP_FLAG_EXPANDABLE) == 0) {
		return 0;
	}

	// The new chunk is the heap's size, or as much as this block needs if that's more. sysmem
	// sizes it to the alignment exactly; aligning ours costs at most align - 8 more.
	BlockAllocator *partition = BlockAllocatorFromID(heap->partitionId);
	if (!partition) {
		return 0;
	}
	const u64 needed = (u64)blockSize + KERNEL_HEAP_CHUNK_OVERHEAD + (align - KERNEL_HEAP_GRAIN);
	if (needed > 0xFFFFFFFF) {
		return 0;
	}
	const u32 chunkSize = std::max(heap->size, (u32)needed);
	u32 chunkAllocSize = chunkSize;
	// Always from the bottom of the partition, whatever the first chunk did.
	u32 chunkAddr = partition->Alloc(chunkAllocSize, false, StringFromFormat("KernelHeap/%s", heap->name.c_str()).c_str());
	if (chunkAddr == (u32)-1) {
		return 0;
	}

	auto chunk = std::make_unique<KernelHeapChunk>();
	chunk->address = chunkAddr;
	chunk->size = chunkSize;
	chunk->alloc.Init(chunkAddr + KERNEL_HEAP_CHUNK_HEADER_SIZE, chunkSize - KERNEL_HEAP_CHUNK_OVERHEAD, true);
	memSize = blockSize;
	addr = chunk->alloc.AllocAligned(memSize, KERNEL_HEAP_GRAIN, align, true);
	if (addr == (u32)-1) {
		// Shouldn't happen, it was sized for this.
		partition->Free(chunkAddr);
		return 0;
	}
	heap->extraChunks.push_back(std::move(chunk));
	return addr;
}

static int sceKernelAllocHeapMemory(int heapId, int size) {
	u32 error;
	KernelHeap *heap = kernelObjects.Get<KernelHeap>(heapId, error);
	if (!heap) {
		// Returns a pointer, so every failure is a null pointer rather than an error code.
		return hleLogError(Log::sceKernel, 0, "invalid heapId");
	}

	u32 addr = KernelHeapAlloc(heap, (u32)size, 0);
	if (addr == 0) {
		// This returns a pointer, so failure is a null pointer - not the allocator's -1.
		return hleLogError(Log::sceKernel, 0, "failed to allocate %d bytes", size);
	}
	return hleLogInfo(Log::sceKernel, addr);
}

static int sceKernelDeleteHeap(int heapId) {
	u32 error;
	KernelHeap *heap = kernelObjects.Get<KernelHeap>(heapId, error);
	if (!heap)
		return hleLogError(Log::sceKernel, error, "invalid heapId");

	// Not using heap->partitionId here for backwards compatibility with old save states.
	BlockAllocator *allocator = BlockAllocatorFromAddr(heap->address);
	if (allocator)
		allocator->Free(heap->address);
	heap->FreeExtraChunks();
	kernelObjects.Destroy<KernelHeap>(heap->uid);
	return hleLogInfo(Log::sceKernel, 0);
}

static u32 sceKernelPartitionTotalFreeMemSize(int partitionId) {
	BlockAllocator *allocator = BlockAllocatorFromID(partitionId);
	// TODO: Validate error code.
	if (!allocator)
		return hleLogError(Log::sceKernel, SCE_KERNEL_ERROR_ILLEGAL_ARGUMENT, "invalid partition");
	return hleLogWarning(Log::sceKernel, allocator->GetTotalFreeBytes());
}

static u32 sceKernelPartitionMaxFreeMemSize(int partitionId) {
	BlockAllocator *allocator = BlockAllocatorFromID(partitionId);
	// TODO: Validate error code.
	if (!allocator)
		return hleLogError(Log::sceKernel, SCE_KERNEL_ERROR_ILLEGAL_ARGUMENT, "invalid partition");
	return hleLogWarning(Log::sceKernel, allocator->GetLargestFreeBlockSize());
}

static u32 sceKernelGetUidmanCB() {
	ERROR_LOG_REPORT(Log::sceKernel, "UNIMP sceKernelGetUidmanCB");
	return 0;
}

static int sceKernelFreeHeapMemory(int heapId, u32 block) {
	u32 error;
	KernelHeap* heap = kernelObjects.Get<KernelHeap>(heapId, error);
	if (!heap)
		return hleLogError(Log::sceKernel, error, "invalid heapId");
	if (block == 0) {
		return hleLogInfo(Log::sceKernel, 0, "heapId,0: block");
	}
	if (heap->alloc.FreeExact(block)) {
		return hleLogInfo(Log::sceKernel, 0, "heapId, block");
	}
	for (size_t i = 0; i < heap->extraChunks.size(); i++) {
		KernelHeapChunk *chunk = heap->extraChunks[i].get();
		if (!chunk->alloc.FreeExact(block)) {
			continue;
		}
		// Like sysmem, give an extra chunk back to the partition once it's empty. The first one stays.
		if (chunk->alloc.GetTotalFreeBytes() == chunk->alloc.GetRangeSize()) {
			BlockAllocator *allocator = BlockAllocatorFromAddr(chunk->address);
			if (allocator) {
				allocator->Free(chunk->address);
			}
			heap->extraChunks.erase(heap->extraChunks.begin() + i);
		}
		return hleLogInfo(Log::sceKernel, 0, "heapId, block");
	}
	return hleLogError(Log::sceKernel, SCE_KERNEL_ERROR_INVALID_POINTER, "invalid pointer %08x", block);
}

static int sceKernelAllocHeapMemoryWithOption(int heapId, u32 memSize, u32 paramsPtr) {
	u32 error;
	KernelHeap* heap = kernelObjects.Get<KernelHeap>(heapId, error);
	// Returns a pointer, so every failure below is a null pointer rather than an error code.
	if (!heap)
		return hleLogError(Log::sceKernel, 0, "invalid heapId");
	u32 grain = 4;
	// 0 is ignored.
	if (paramsPtr != 0) {
		if (!Memory::IsValid4AlignedRange(paramsPtr, 8))
			return hleLogError(Log::sceKernel, 0, "invalid paramsPtr");
		// The size field is not validated at all - sysmem/kernel/heap sweeps 0, 4, 8, 12 and
		// 0x100 through here and every one of them allocates. Only the alignment matters.
		grain = Memory::ReadUnchecked_U32(paramsPtr + 4);
		// And it has to be a power of two from 4 to 0x80. 0 means "no preference", 1 and 2 are
		// refused just as firmly as 0x100 and up.
		if (grain == 0) {
			grain = 4;
		} else if (grain < 4 || grain > 0x80 || (grain & (grain - 1)) != 0) {
			return hleLogWarning(Log::sceKernel, 0, "invalid alignment %d", grain);
		}
	}
	u32 addr = KernelHeapAlloc(heap, memSize, grain);
	if (addr == 0) {
		// This returns a pointer, so failure is a null pointer - not the allocator's -1.
		return hleLogError(Log::sceKernel, 0, "failed to allocate %d bytes", memSize);
	}
	return hleLogInfo(Log::sceKernel, addr);
}

// 0 for a PSP-1000, 1 for a PSP-2000, the same numbering as PSP_MODEL_*. The shell goes by this to
// decide what the model has, and a firmware installed for a PSP-1000 only has that model's files:
// answering Slim made 3.71 offer the Slim's extra theme colors with no images (13-27.bmp) and 6.61
// stop at its red error screen (#22909).
static int sceKernelGetModel() {
	return hleLogDebug(Log::sceKernel, Memory::g_PSPModel);
}

// The VSH's sceVshBridge_Driver hands the kernel the PARAM.SFO details of the game it's about to
// launch. Our HLE LoadExec reads the PBP itself, so there's nothing to keep, but some firmware versions
// (2.00, 5.xx) give up on the launch unless this succeeds.
static int sceKernelSetParamSfo() {
	return hleLogDebug(Log::sceKernel, 0);
}

// Both configure things PPSSPP has no equivalent of - which kernel image a reboot would use, and
// whether the UMD read cache is on. Accepted and ignored; the VSH calls them once each during
// startup and only cares that they succeed.
static int sceKernelSetRebootKernel(u32 arg) {
	return hleLogWarning(Log::sceKernel, 0, "UNIMPL");
}

static int sceKernelSetUmdCacheOn(int on) {
	return hleLogWarning(Log::sceKernel, 0, "UNIMPL");
}

// A PS1 EBOOT declares none, and the POPS manager breaks unless it reads at least 3.00.
static int sceKernelGetCompiledSdkVersionForKernel() {
	int version = sceKernelGetCompiledSdkVersion();
	if (version == 0 && PopsBootActive()) {
		version = 0x06060010;
	}
	return hleLogDebug(Log::sceKernel, version);
}

static u32 sceKernelMemset(u32 addr, int value, u32 size) {
	if (Memory::IsValidRange(addr, size)) {
		Memory::Memset(addr, (u8)value, size, "KernelMemset");
	}
	return hleLogDebug(Log::sceKernel, addr);
}

// The POPS manager uses it to make a file descriptor it opened usable from user mode. Ours
// aren't access-checked, so report no such UID and it skips that.
//
// usbpspcm.prx asks it about the thread an app registers with its devctl (0x03415001), and wants
// the attribute (the u16 at 0x16 of the block) to have bit 1 when the caller is in user mode: the
// thread is the app's to use. Only a thread gets a block for that, with a UID, and that attribute.
static int sceKernelGetUIDcontrolBlock(SceUID uid, u32 controlBlockPtr) {
	int type = 0;
	if (kernelObjects.GetIDType(uid, &type) && type == SCE_KERNEL_TMID_Thread && Memory::IsValidRange(controlBlockPtr, 4)) {
		// One block is enough: the caller reads it right away. It is made again if the memory went
		// away (a state was loaded).
		static u32 controlBlockAddr = 0;
		const u32 blockSize = 0x20;
		if (controlBlockAddr == 0 || kernelMemory.IsBlockFree(controlBlockAddr)) {
			u32 size = blockSize;
			controlBlockAddr = kernelMemory.Alloc(size, false, "UIDcontrolBlock");
			if (controlBlockAddr == (u32)-1) {
				controlBlockAddr = 0;
				return hleLogError(Log::sceKernel, SCE_KERNEL_ERROR_NO_MEMORY, "no memory for a control block");
			}
		}
		Memory::Memset(controlBlockAddr, 0, blockSize, "UIDcontrolBlock");
		Memory::WriteUnchecked_U32(uid, controlBlockAddr + 0x0C);
		Memory::WriteUnchecked_U16(0x0002, controlBlockAddr + 0x16);
		Memory::WriteUnchecked_U32(controlBlockAddr, controlBlockPtr);
		return hleLogDebug(Log::sceKernel, 0, "a block for the thread");
	}
	return hleLogDebug(Log::sceKernel, SCE_KERNEL_ERROR_UNKNOWN_UID, "no control blocks");
}

// Fills size bytes at buf with a 32-bit word (sysmem.prx stores it 64 bytes at a time). An unaligned
// buf does nothing and returns 0. utility.prx clears volatile memory with it after some dialogs.
static u32 sceKernelMemset32(u32 buf, u32 word, u32 size) {
	if (buf & 3) {
		return hleLogWarning(Log::sceKernel, 0, "unaligned");
	}
	size &= ~3;
	if (!Memory::IsValidRange(buf, size)) {
		return hleLogError(Log::sceKernel, 0, "bad range");
	}
	for (u32 i = 0; i < size; i += 4) {
		Memory::WriteUnchecked_U32(word, buf + i);
	}
	NotifyMemInfo(MemBlockFlags::WRITE, buf, size, "KernelMemset32");
	return hleLogDebug(Log::sceKernel, buf);
}

// The POPS manager's module_start registers its version key function here.
static int SysMemForKernel_310802A9(u32 func) {
	__PopsBootSetVersionKeyFunc(func);
	return hleLogInfo(Log::sceKernel, 0);
}

const HLEFunction SysMemForKernel[] = {
	{ 0X96A3CE2C, &WrapI_U<sceKernelSetRebootKernel>,              "sceKernelSetRebootKernel",           'i', "x",     HLE_KERNEL_SYSCALL },
	{ 0X1404C1AA, &WrapI_I<sceKernelSetUmdCacheOn>,                "sceKernelSetUmdCacheOn",             'i', "i",     HLE_KERNEL_SYSCALL },
	{ 0X636C953B, &WrapI_II<sceKernelAllocHeapMemory>,             "sceKernelAllocHeapMemory",           'x', "ii",    HLE_KERNEL_SYSCALL },
	{ 0XC9805775, &WrapI_I<sceKernelDeleteHeap>,                   "sceKernelDeleteHeap",                'i', "i" ,    HLE_KERNEL_SYSCALL },
	{ 0X1C1FBFE7, &WrapI_IIIC<sceKernelCreateHeap>,                "sceKernelCreateHeap",                'i', "iixs",  HLE_KERNEL_SYSCALL },
	{ 0x7158CE7E, &WrapI_ICIUU<sceKernelAllocPartitionMemory>,     "sceKernelAllocPartitionMemory",      'i', "isixx", HLE_KERNEL_SYSCALL },
	{ 0XB6D61D02, &WrapI_I<sceKernelFreePartitionMemory>,          "sceKernelFreePartitionMemory",       'i', "i",     HLE_KERNEL_SYSCALL },
	{ 0xF12A62F7, &WrapU_I<sceKernelGetBlockHeadAddr>,             "sceKernelGetBlockHeadAddr",          'x', "i",     HLE_KERNEL_SYSCALL },
	{ 0x9697CD32, &WrapU_I<sceKernelPartitionTotalFreeMemSize>,    "sceKernelPartitionTotalFreeMemSize", 'x', "i" ,    HLE_KERNEL_SYSCALL },
	{ 0xE6581468, &WrapU_I<sceKernelPartitionMaxFreeMemSize>,      "sceKernelPartitionMaxFreeMemSize",   'x', "i" ,    HLE_KERNEL_SYSCALL },
	{ 0X3FC9AE6A, &WrapU_V<sceKernelDevkitVersion>,                "sceKernelDevkitVersion",             'x', "" ,     HLE_KERNEL_SYSCALL },
	{ 0X536AD5E1, &WrapU_V<sceKernelGetUidmanCB>,                  "sceKernelGetUidmanCB",               'i', "i" ,    HLE_KERNEL_SYSCALL },
	{ 0X7B749390, &WrapI_IU<sceKernelFreeHeapMemory>,              "sceKernelFreeHeapMemory",            'i', "ix" ,   HLE_KERNEL_SYSCALL },
	{ 0XEB7A74DB, &WrapI_IUU<sceKernelAllocHeapMemoryWithOption>,  "sceKernelAllocHeapMemoryWithOption", 'x', "iip" ,  HLE_KERNEL_SYSCALL },
	{ 0x6373995d, &WrapI_V<sceKernelGetModel>,                     "sceKernelGetModel",                  'i', "",      HLE_KERNEL_SYSCALL },  // 220
	{ 0x07C586A1, &WrapI_V<sceKernelGetModel>,                     "sceKernelGetModel",                  'i', "",      HLE_KERNEL_SYSCALL },  // 220
	// The 5.xx NID for the same call.
	{ 0xDA07DC6E, &WrapI_V<sceKernelGetModel>,                     "sceKernelGetModel",                  'i', "",      HLE_KERNEL_SYSCALL },
	// 3.95/4.05, 6.00/6.20 and 6.31/6.39 each use another NID again.
	{ 0x4823B9D9, &WrapI_V<sceKernelGetModel>,                     "sceKernelGetModel",                  'i', "",      HLE_KERNEL_SYSCALL },
	{ 0x864EBFD7, &WrapI_V<sceKernelGetModel>,                     "sceKernelGetModel",                  'i', "",      HLE_KERNEL_SYSCALL },
	{ 0x458A70B5, &WrapI_V<sceKernelGetModel>,                     "sceKernelGetModel",                  'i', "",      HLE_KERNEL_SYSCALL },
	{ 0xA3B0B6BC, &WrapI_V<sceKernelGetModel>,                     "sceKernelGetModel",                  'i', "",      HLE_KERNEL_SYSCALL },
	// sceKernelSetParamSfo: the old NID (up to 3.xx), 5.xx's (DC-M33's NID resolver), and 6.60's (uOFW).
	{ 0xF91FE6AA, &WrapI_V<sceKernelSetParamSfo>,                  "sceKernelSetParamSfo",               'i', "",      HLE_KERNEL_SYSCALL },
	{ 0xC2460DD5, &WrapI_V<sceKernelSetParamSfo>,                  "sceKernelSetParamSfo",               'i', "",      HLE_KERNEL_SYSCALL },
	{ 0x807179E7, &WrapI_V<sceKernelSetParamSfo>,                  "sceKernelSetParamSfo",               'i', "",      HLE_KERNEL_SYSCALL },
	// 6.60's NID.
	{ 0xB4F00CB5, &WrapI_V<sceKernelGetCompiledSdkVersionForKernel>, "sceKernelGetCompiledSdkVersion",   'x', "",      HLE_KERNEL_SYSCALL },
	{ 0x8AE776AF, &WrapU_UIU<sceKernelMemset>,                     "sceKernelMemset",                    'x', "xix",   HLE_KERNEL_SYSCALL },
	{ 0xC90B0992, &WrapI_IU<sceKernelGetUIDcontrolBlock>,          "sceKernelGetUIDcontrolBlock",        'i', "ix",    HLE_KERNEL_SYSCALL },
	{ 0x310802A9, &WrapI_U<SysMemForKernel_310802A9>,              "SysMemForKernel_310802A9",           'i', "x",     HLE_KERNEL_SYSCALL },
	{ 0xEF29061C, &WrapU_V<sceKernelGetGameInfo>,                  "sceKernelGetGameInfo",               'x', "",      HLE_KERNEL_SYSCALL },
	{ 0x22A114DC, &WrapU_UUU<sceKernelMemset32>,                   "sceKernelMemset32",                  'x', "xxx",   HLE_KERNEL_SYSCALL },
	{ 0x58148f07, &WrapI_IIIC<sceKernelCreateHeap>,                "sceKernelCreateHeap",                'i', "iixs",  HLE_KERNEL_SYSCALL },
	{ 0x23d81675, &WrapI_II<sceKernelAllocHeapMemory>,             "sceKernelAllocHeapMemory",           'x', "ii",    HLE_KERNEL_SYSCALL },
	{ 0xf2284ecc, &WrapI_IUU<sceKernelAllocHeapMemoryWithOption>,  "sceKernelAllocHeapMemoryWithOption", 'x', "iip" ,  HLE_KERNEL_SYSCALL },
	{ 0xdd6512d0, &WrapI_I<sceKernelDeleteHeap>,                   "sceKernelDeleteHeap",                'i', "i" ,    HLE_KERNEL_SYSCALL },
	{ 0x87c2ab85, &WrapI_IU<sceKernelFreeHeapMemory>,              "sceKernelFreeHeapMemory",            'i', "ix" ,   HLE_KERNEL_SYSCALL },
};

void Register_SysMemForKernel() {
	RegisterHLEModule("SysMemForKernel", ARRAY_SIZE(SysMemForKernel), SysMemForKernel);
}
