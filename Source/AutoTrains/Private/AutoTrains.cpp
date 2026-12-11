#include "AutoTrains.h"
#include "EngineUtils.h"
#include "FGTrain.h"
#include "HAL/FileManager.h"
#include "Misc/OutputDeviceFile.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"

DEFINE_LOG_CATEGORY(LogAutoTrains);

namespace
{
	// Each train's log name, worked out once per frame for all trains (on the game thread).
	TMap<const AFGTrain*, FString> GTrainNames;
	uint64 GTrainNameFrame = MAX_uint64;
	TWeakObjectPtr<UWorld> GTrainNameWorld;
}

FString ATTrainName(const AFGTrain* Train)
{
	if (!Train)
	{
		return TEXT("?");
	}
	UWorld* World = Train->GetWorld();
	if (!World || !IsInGameThread())
	{
		return Train->GetTrainName().ToString();
	}
	if (GTrainNameFrame != GFrameCounter || GTrainNameWorld.Get() != World)
	{
		GTrainNameFrame = GFrameCounter;
		GTrainNameWorld = World;
		GTrainNames.Reset();
		TMap<FString, int32> Counts;
		for (TActorIterator<AFGTrain> It(World); It; ++It)
		{
			const FString& Name = GTrainNames.Add(*It, It->GetTrainName().ToString());
			++Counts.FindOrAdd(Name);
		}
		for (TPair<const AFGTrain*, FString>& Pair : GTrainNames)
		{
			if (Counts.FindRef(Pair.Value) > 1)
			{
				Pair.Value = FString::Printf(TEXT("%s #%s"), *Pair.Value, *Pair.Key->GetName().Right(4));
			}
		}
	}
	if (const FString* Name = GTrainNames.Find(Train))
	{
		return *Name;
	}
	return Train->GetTrainName().ToString();
}

namespace ATLog
{
	namespace
	{
		// The file is rolled past this size [bytes]; this many rolled files are kept.
		constexpr int64 RollBytes = 64ll * 1024 * 1024;
		constexpr int32 RolledFiles = 3;
		FCriticalSection GLock;
		TUniquePtr<FOutputDeviceFile> GFile;
		FString GPath;
		int64 GBytes = 0;
		const FName GCategory(TEXT("LogAutoTrains"));

		FString RolledPath(int32 Number)
		{
			return FPaths::GetPath(GPath) / FString::Printf(TEXT("AutoTrains-%d.log"), Number);
		}

		// Under GLock: closes the file, shifts AutoTrains.log to AutoTrains-1.log and on (dropping the oldest) and opens a
		// new one.
		void Roll()
		{
			if (GFile.IsValid())
			{
				GFile->TearDown();
				GFile.Reset();
			}
			IFileManager& Files = IFileManager::Get();
			Files.Delete(*RolledPath(RolledFiles), false, false, true);
			for (int32 Number = RolledFiles - 1; Number >= 1; --Number)
			{
				if (Files.FileExists(*RolledPath(Number)))
				{
					Files.Move(*RolledPath(Number + 1), *RolledPath(Number), true, true, false, true);
				}
			}
			if (Files.FileExists(*GPath))
			{
				Files.Move(*RolledPath(1), *GPath, true, true, false, true);
			}
			GFile = MakeUnique<FOutputDeviceFile>(*GPath, true, false, false);
			GBytes = 0;
		}
	}

	void Start()
	{
		FScopeLock Lock(&GLock);
		if (GFile.IsValid())
		{
			return;
		}
		GPath = FPaths::ConvertRelativePathToFull(FPaths::ProjectLogDir() / TEXT("AutoTrains") / TEXT("AutoTrains.log"));
		IFileManager::Get().MakeDirectory(*FPaths::GetPath(GPath), true);
		Roll();
	}

	void Stop()
	{
		FScopeLock Lock(&GLock);
		if (GFile.IsValid())
		{
			GFile->TearDown();
			GFile.Reset();
		}
	}

	void Write(ELogVerbosity::Type Verbosity, const FString& Text)
	{
		// The game's log: the first line of what matters to everyone.
		if (Verbosity <= ELogVerbosity::Display)
		{
			int32 LineEnd = INDEX_NONE;
			const FString First = Text.FindChar(TEXT('\n'), LineEnd) ? Text.Left(LineEnd) + TEXT(" (more in AutoTrains.log)") : Text;
			switch (Verbosity)
			{
			case ELogVerbosity::Error:
			case ELogVerbosity::Fatal:
				UE_LOG(LogAutoTrains, Error, TEXT("%s"), *First);
				break;
			case ELogVerbosity::Warning:
				UE_LOG(LogAutoTrains, Warning, TEXT("%s"), *First);
				break;
			default:
				UE_LOG(LogAutoTrains, Display, TEXT("%s"), *First);
				break;
			}
		}
		FScopeLock Lock(&GLock);
		if (!GFile.IsValid())
		{
			// Not open (before the module started or after it stopped): the game's log has it.
			if (Verbosity > ELogVerbosity::Display)
			{
				UE_LOG(LogAutoTrains, Log, TEXT("%s"), *Text);
			}
			return;
		}
		GFile->Serialize(*Text, Verbosity, GCategory);
		GBytes += Text.Len() + 48;
		if (GBytes >= RollBytes)
		{
			Roll();
		}
	}
}

void FAutoTrainsModule::StartupModule()
{
	ATLog::Start();
	AT_LOG(Display, TEXT("Auto Trains module starting; the full log is in %s"), *FPaths::ConvertRelativePathToFull(FPaths::ProjectLogDir() / TEXT("AutoTrains") / TEXT("AutoTrains.log")));
}

void FAutoTrainsModule::ShutdownModule()
{
	ATLog::Stop();
}

IMPLEMENT_MODULE(FAutoTrainsModule, AutoTrains)
