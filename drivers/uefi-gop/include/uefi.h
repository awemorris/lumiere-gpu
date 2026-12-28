/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Minimal UEFI 2.10 declarations for the GHCI PCIe GOP driver.
 *
 * Only the services, protocols, and fields used by the driver and its host
 * tests are typed; unused table entries retain their exact layout slots as
 * untyped pointers.
 */

#ifndef GHCI_GOP_UEFI_H
#define GHCI_GOP_UEFI_H

#include <stddef.h>
#include <stdint.h>

/*
 * UEFI calling convention.  Windows PE32+ x86_64 targets and MSVC use the
 * Microsoft x64 ABI natively, and host unit tests run under the host ABI.
 */
#if defined(_WIN64) || defined(_MSC_VER) || defined(GHCI_GOP_HOST_TEST)
#define EFIAPI
#elif defined(__x86_64__)
#define EFIAPI __attribute__((ms_abi))
#else
#define EFIAPI
#endif

/* UEFI status codes; errors have bit 63 set. */
#define EFI_SUCCESS			((EFI_STATUS)0)
#define EFI_LOAD_ERROR			0x8000000000000001ULL
#define EFI_INVALID_PARAMETER		0x8000000000000002ULL
#define EFI_UNSUPPORTED			0x8000000000000003ULL
#define EFI_BAD_BUFFER_SIZE		0x8000000000000004ULL
#define EFI_BUFFER_TOO_SMALL		0x8000000000000005ULL
#define EFI_NOT_READY			0x8000000000000006ULL
#define EFI_DEVICE_ERROR		0x8000000000000007ULL
#define EFI_OUT_OF_RESOURCES		0x8000000000000009ULL
#define EFI_NOT_FOUND			0x800000000000000eULL
#define EFI_ACCESS_DENIED		0x800000000000000fULL
#define EFI_TIMEOUT			0x8000000000000012ULL
#define EFI_ALREADY_STARTED		0x8000000000000014ULL
#define EFI_ERROR(status)		(((status) & 0x8000000000000000ULL) != 0ULL)

/* OpenProtocol attributes and InstallProtocolInterface interface type. */
#define EFI_NATIVE_INTERFACE			0U
#define EFI_OPEN_PROTOCOL_BY_HANDLE_PROTOCOL	0x00000001U
#define EFI_OPEN_PROTOCOL_GET_PROTOCOL		0x00000002U
#define EFI_OPEN_PROTOCOL_TEST_PROTOCOL		0x00000004U
#define EFI_OPEN_PROTOCOL_BY_CHILD_CONTROLLER	0x00000008U
#define EFI_OPEN_PROTOCOL_BY_DRIVER		0x00000010U
#define EFI_OPEN_PROTOCOL_EXCLUSIVE		0x00000020U

/* Device path node type and subtype constants. */
#define EFI_DP_TYPE_ACPI		0x02U
#define EFI_DP_SUBTYPE_ACPI_ADR		0x03U
#define EFI_DP_TYPE_END			0x7fU
#define EFI_DP_SUBTYPE_END_ENTIRE	0xffU

/* PCI I/O attribute bitmask values (UEFI 2.10 Section 14.4). */
#define EFI_PCI_IO_ATTRIBUTE_MEMORY_WRITE_COMBINE	0x0080ULL
#define EFI_PCI_IO_ATTRIBUTE_IO				0x0100ULL
#define EFI_PCI_IO_ATTRIBUTE_MEMORY			0x0200ULL
#define EFI_PCI_IO_ATTRIBUTE_BUS_MASTER			0x0400ULL

/* ACPI resource descriptor tags returned by PciIo->GetBarAttributes. */
#define EFI_ACPI_QWORD_ADDRESS_SPACE_DESCRIPTOR		0x8aU
#define EFI_ACPI_END_TAG_DESCRIPTOR			0x79U
#define EFI_ACPI_ADDRESS_SPACE_TYPE_MEM			0x00U
#define EFI_ACPI_QWORD_DESCRIPTOR_MIN_LEN		43U

/* Memory allocation types used by UEFI Boot Services. */
enum efi_memory_type {
	EfiReservedMemoryType,
	EfiLoaderCode,
	EfiLoaderData,
	EfiBootServicesCode,
	EfiBootServicesData,
	EfiRuntimeServicesCode,
	EfiRuntimeServicesData,
	EfiConventionalMemory,
	EfiUnusableMemory,
	EfiACPIReclaimMemory,
	EfiACPIMemoryNVS,
	EfiMemoryMappedIO,
	EfiMemoryMappedIOPortSpace,
	EfiPalCode,
	EfiPersistentMemory,
	EfiUnacceptedMemoryType,
	EfiMaxMemoryType
};

/* Access widths for EFI_PCI_IO_PROTOCOL memory and configuration transfers. */
enum efi_pci_io_protocol_width {
	EfiPciIoWidthUint8,
	EfiPciIoWidthUint16,
	EfiPciIoWidthUint32,
	EfiPciIoWidthUint64,
	EfiPciIoWidthFifoUint8,
	EfiPciIoWidthFifoUint16,
	EfiPciIoWidthFifoUint32,
	EfiPciIoWidthFifoUint64,
	EfiPciIoWidthFillUint8,
	EfiPciIoWidthFillUint16,
	EfiPciIoWidthFillUint32,
	EfiPciIoWidthFillUint64,
	EfiPciIoWidthMaximum
};

/* Attribute operations for EFI_PCI_IO_PROTOCOL.Attributes. */
enum efi_pci_io_protocol_attribute_operation {
	EfiPciIoAttributeOperationGet,
	EfiPciIoAttributeOperationSet,
	EfiPciIoAttributeOperationEnable,
	EfiPciIoAttributeOperationDisable,
	EfiPciIoAttributeOperationSupported,
	EfiPciIoAttributeOperationMaximum
};

/* Pixel memory layouts reported by EFI_GRAPHICS_OUTPUT_PROTOCOL. */
enum efi_graphics_pixel_format {
	PixelRedGreenBlueReserved8BitPerColor,
	PixelBlueGreenRedReserved8BitPerColor,
	PixelBitMask,
	PixelBltOnly,
	PixelFormatMax
};

/* Block transfer operations supported by EFI_GRAPHICS_OUTPUT_PROTOCOL.Blt. */
enum efi_graphics_output_blt_operation {
	EfiBltVideoFill,
	EfiBltVideoToBltBuffer,
	EfiBltBufferToVideo,
	EfiBltVideoToVideo,
	EfiGraphicsOutputBltOperationMax
};

/* UEFI scalar types. */
typedef uint8_t BOOLEAN;
typedef uint16_t CHAR16;
typedef uint8_t UINT8;
typedef uint16_t UINT16;
typedef uint32_t UINT32;
typedef uint64_t UINT64;
typedef uintptr_t UINTN;
typedef uint64_t EFI_STATUS;
typedef void *EFI_HANDLE;
typedef void *EFI_EVENT;
typedef uint64_t EFI_PHYSICAL_ADDRESS;
typedef uint64_t EFI_VIRTUAL_ADDRESS;

/* Protocol and table identifier. */
typedef struct {
	UINT32 Data1;
	UINT16 Data2;
	UINT16 Data3;
	UINT8 Data4[8];
} EFI_GUID;

/* Common header at the beginning of every UEFI system table. */
typedef struct {
	UINT64 Signature;
	UINT32 Revision;
	UINT32 HeaderSize;
	UINT32 CRC32;
	UINT32 Reserved;
} EFI_TABLE_HEADER;

/* Header of one node in a UEFI device path. */
typedef struct {
	UINT8 Type;
	UINT8 SubType;
	UINT8 Length[2];
} EFI_DEVICE_PATH_PROTOCOL;

/* ACPI _ADR device path node identifying one display output child. */
typedef struct {
	EFI_DEVICE_PATH_PROTOCOL Header;
	UINT32 ADR;
} ACPI_ADR_DEVICE_PATH;

/* Forward declarations for self-referential UEFI protocol tables. */
struct efi_boot_services;
struct efi_system_table;
struct efi_driver_binding_protocol;
struct efi_component_name2_protocol;
struct efi_pci_io_protocol;
struct efi_graphics_output_protocol;

/* Boot Services function pointer types used by the driver. */
typedef EFI_STATUS (EFIAPI *EFI_ALLOCATE_POOL)(int, UINTN, void **);
typedef EFI_STATUS (EFIAPI *EFI_FREE_POOL)(void *);
typedef EFI_STATUS (EFIAPI *EFI_INSTALL_PROTOCOL_INTERFACE)(
	EFI_HANDLE *, const EFI_GUID *, UINT32, void *);
typedef EFI_STATUS (EFIAPI *EFI_UNINSTALL_PROTOCOL_INTERFACE)(
	EFI_HANDLE, const EFI_GUID *, void *);
typedef EFI_STATUS (EFIAPI *EFI_HANDLE_PROTOCOL)(
	EFI_HANDLE, const EFI_GUID *, void **);
typedef EFI_STATUS (EFIAPI *EFI_STALL)(UINTN);
typedef EFI_STATUS (EFIAPI *EFI_OPEN_PROTOCOL)(
	EFI_HANDLE, const EFI_GUID *, void **, EFI_HANDLE, EFI_HANDLE, UINT32);
typedef EFI_STATUS (EFIAPI *EFI_CLOSE_PROTOCOL)(
	EFI_HANDLE, const EFI_GUID *, EFI_HANDLE, EFI_HANDLE);
typedef EFI_STATUS (EFIAPI *EFI_IMAGE_UNLOAD)(EFI_HANDLE);

/* Boot Services table, preserving every UEFI 2.10 slot offset. */
typedef struct efi_boot_services {
	EFI_TABLE_HEADER Hdr;
	void *RaiseTPL;
	void *RestoreTPL;
	void *AllocatePages;
	void *FreePages;
	void *GetMemoryMap;
	EFI_ALLOCATE_POOL AllocatePool;
	EFI_FREE_POOL FreePool;
	void *CreateEvent;
	void *SetTimer;
	void *WaitForEvent;
	void *SignalEvent;
	void *CloseEvent;
	void *CheckEvent;
	EFI_INSTALL_PROTOCOL_INTERFACE InstallProtocolInterface;
	void *ReinstallProtocolInterface;
	EFI_UNINSTALL_PROTOCOL_INTERFACE UninstallProtocolInterface;
	EFI_HANDLE_PROTOCOL HandleProtocol;
	void *Reserved;
	void *RegisterProtocolNotify;
	void *LocateHandle;
	void *LocateDevicePath;
	void *InstallConfigurationTable;
	void *LoadImage;
	void *StartImage;
	void *Exit;
	void *UnloadImage;
	void *ExitBootServices;
	void *GetNextMonotonicCount;
	EFI_STALL Stall;
	void *SetWatchdogTimer;
	void *ConnectController;
	void *DisconnectController;
	EFI_OPEN_PROTOCOL OpenProtocol;
	EFI_CLOSE_PROTOCOL CloseProtocol;
	void *OpenProtocolInformation;
	void *ProtocolsPerHandle;
	void *LocateHandleBuffer;
	void *LocateProtocol;
	void *InstallMultipleProtocolInterfaces;
	void *UninstallMultipleProtocolInterfaces;
	void *CalculateCrc32;
	void *CopyMem;
	void *SetMem;
	void *CreateEventEx;
} EFI_BOOT_SERVICES;

/* System Table passed to the driver image entry point. */
typedef struct efi_system_table {
	EFI_TABLE_HEADER Hdr;
	CHAR16 *FirmwareVendor;
	UINT32 FirmwareRevision;
	EFI_HANDLE ConsoleInHandle;
	void *ConIn;
	EFI_HANDLE ConsoleOutHandle;
	void *ConOut;
	EFI_HANDLE StandardErrorHandle;
	void *StdErr;
	void *RuntimeServices;
	EFI_BOOT_SERVICES *BootServices;
	UINTN NumberOfTableEntries;
	void *ConfigurationTable;
} EFI_SYSTEM_TABLE;

/* Loaded Image Protocol installed on the driver's own image handle. */
typedef struct {
	UINT32 Revision;
	EFI_HANDLE ParentHandle;
	EFI_SYSTEM_TABLE *SystemTable;
	EFI_HANDLE DeviceHandle;
	EFI_DEVICE_PATH_PROTOCOL *FilePath;
	void *Reserved;
	UINT32 LoadOptionsSize;
	void *LoadOptions;
	void *ImageBase;
	UINT64 ImageSize;
	int ImageCodeType;
	int ImageDataType;
	EFI_IMAGE_UNLOAD Unload;
} EFI_LOADED_IMAGE_PROTOCOL;

/* Driver Binding Protocol method types. */
typedef EFI_STATUS (EFIAPI *EFI_DRIVER_BINDING_SUPPORTED)(
	struct efi_driver_binding_protocol *, EFI_HANDLE, EFI_DEVICE_PATH_PROTOCOL *);
typedef EFI_STATUS (EFIAPI *EFI_DRIVER_BINDING_START)(
	struct efi_driver_binding_protocol *, EFI_HANDLE, EFI_DEVICE_PATH_PROTOCOL *);
typedef EFI_STATUS (EFIAPI *EFI_DRIVER_BINDING_STOP)(
	struct efi_driver_binding_protocol *, EFI_HANDLE, UINTN, EFI_HANDLE *);

/* Driver Binding Protocol installed on the driver image handle. */
typedef struct efi_driver_binding_protocol {
	EFI_DRIVER_BINDING_SUPPORTED Supported;
	EFI_DRIVER_BINDING_START Start;
	EFI_DRIVER_BINDING_STOP Stop;
	UINT32 Version;
	EFI_HANDLE ImageHandle;
	EFI_HANDLE DriverBindingHandle;
} EFI_DRIVER_BINDING_PROTOCOL;

/* Component Name 2 Protocol method types. */
typedef EFI_STATUS (EFIAPI *EFI_COMPONENT_NAME2_GET_DRIVER_NAME)(
	struct efi_component_name2_protocol *, char *, CHAR16 **);
typedef EFI_STATUS (EFIAPI *EFI_COMPONENT_NAME2_GET_CONTROLLER_NAME)(
	struct efi_component_name2_protocol *, EFI_HANDLE, EFI_HANDLE, char *, CHAR16 **);

/* Component Name 2 Protocol providing human-readable driver and controller names. */
typedef struct efi_component_name2_protocol {
	EFI_COMPONENT_NAME2_GET_DRIVER_NAME GetDriverName;
	EFI_COMPONENT_NAME2_GET_CONTROLLER_NAME GetControllerName;
	char *SupportedLanguages;
} EFI_COMPONENT_NAME2_PROTOCOL;

/* PCI I/O Protocol method types. */
typedef EFI_STATUS (EFIAPI *EFI_PCI_IO_PROTOCOL_IO_MEM)(
	struct efi_pci_io_protocol *, int, UINT8, UINT64, UINTN, void *);
typedef EFI_STATUS (EFIAPI *EFI_PCI_IO_PROTOCOL_CONFIG)(
	struct efi_pci_io_protocol *, int, UINT32, UINTN, void *);
typedef EFI_STATUS (EFIAPI *EFI_PCI_IO_PROTOCOL_GET_LOCATION)(
	struct efi_pci_io_protocol *, UINTN *, UINTN *, UINTN *, UINTN *);
typedef EFI_STATUS (EFIAPI *EFI_PCI_IO_PROTOCOL_ATTRIBUTES)(
	struct efi_pci_io_protocol *, int, UINT64, UINT64 *);
typedef EFI_STATUS (EFIAPI *EFI_PCI_IO_PROTOCOL_GET_BAR_ATTRIBUTES)(
	struct efi_pci_io_protocol *, UINT8, UINT64 *, void **);

/* Paired read and write operations for PCI memory or I/O BAR spaces. */
typedef struct {
	EFI_PCI_IO_PROTOCOL_IO_MEM Read;
	EFI_PCI_IO_PROTOCOL_IO_MEM Write;
} EFI_PCI_IO_PROTOCOL_ACCESS;

/* Paired read and write operations for PCI configuration space. */
typedef struct {
	EFI_PCI_IO_PROTOCOL_CONFIG Read;
	EFI_PCI_IO_PROTOCOL_CONFIG Write;
} EFI_PCI_IO_PROTOCOL_CONFIG_ACCESS;

/* PCI I/O Protocol representing one PCIe function. */
typedef struct efi_pci_io_protocol {
	void *PollMem;
	void *PollIo;
	EFI_PCI_IO_PROTOCOL_ACCESS Mem;
	EFI_PCI_IO_PROTOCOL_ACCESS Io;
	EFI_PCI_IO_PROTOCOL_CONFIG_ACCESS Pci;
	void *CopyMem;
	void *Map;
	void *Unmap;
	void *AllocateBuffer;
	void *FreeBuffer;
	void *Flush;
	EFI_PCI_IO_PROTOCOL_GET_LOCATION GetLocation;
	EFI_PCI_IO_PROTOCOL_ATTRIBUTES Attributes;
	EFI_PCI_IO_PROTOCOL_GET_BAR_ATTRIBUTES GetBarAttributes;
	void *SetBarAttributes;
	UINT64 RomSize;
	void *RomImage;
} EFI_PCI_IO_PROTOCOL;

/* Channel bitmasks for PixelBitMask graphics modes. */
typedef struct {
	UINT32 RedMask;
	UINT32 GreenMask;
	UINT32 BlueMask;
	UINT32 ReservedMask;
} EFI_PIXEL_BITMASK;

/* Description of one graphics output mode. */
typedef struct {
	UINT32 Version;
	UINT32 HorizontalResolution;
	UINT32 VerticalResolution;
	UINT32 PixelFormat;
	EFI_PIXEL_BITMASK PixelInformation;
	UINT32 PixelsPerScanLine;
} EFI_GRAPHICS_OUTPUT_MODE_INFORMATION;

/* Active graphics mode state and linear framebuffer address. */
typedef struct {
	UINT32 MaxMode;
	UINT32 Mode;
	EFI_GRAPHICS_OUTPUT_MODE_INFORMATION *Info;
	UINTN SizeOfInfo;
	EFI_PHYSICAL_ADDRESS FrameBufferBase;
	UINTN FrameBufferSize;
} EFI_GRAPHICS_OUTPUT_PROTOCOL_MODE;

/* One pixel in a BltBuffer: always Blue, Green, Red, Reserved in byte order. */
typedef struct {
	UINT8 Blue;
	UINT8 Green;
	UINT8 Red;
	UINT8 Reserved;
} EFI_GRAPHICS_OUTPUT_BLT_PIXEL;

/* Graphics Output Protocol method types. */
typedef EFI_STATUS (EFIAPI *EFI_GRAPHICS_OUTPUT_PROTOCOL_QUERY_MODE)(
	struct efi_graphics_output_protocol *,
	UINT32,
	UINTN *,
	EFI_GRAPHICS_OUTPUT_MODE_INFORMATION **);
typedef EFI_STATUS (EFIAPI *EFI_GRAPHICS_OUTPUT_PROTOCOL_SET_MODE)(
	struct efi_graphics_output_protocol *, UINT32);
typedef EFI_STATUS (EFIAPI *EFI_GRAPHICS_OUTPUT_PROTOCOL_BLT)(
	struct efi_graphics_output_protocol *,
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL *,
	int,
	UINTN,
	UINTN,
	UINTN,
	UINTN,
	UINTN,
	UINTN,
	UINTN);

/* Graphics Output Protocol installed on a display output child handle. */
typedef struct efi_graphics_output_protocol {
	EFI_GRAPHICS_OUTPUT_PROTOCOL_QUERY_MODE QueryMode;
	EFI_GRAPHICS_OUTPUT_PROTOCOL_SET_MODE SetMode;
	EFI_GRAPHICS_OUTPUT_PROTOCOL_BLT Blt;
	EFI_GRAPHICS_OUTPUT_PROTOCOL_MODE *Mode;
} EFI_GRAPHICS_OUTPUT_PROTOCOL;

/* EDID protocol layout shared by Discovered and Active EDID protocols. */
typedef struct {
	UINT32 SizeOfEdid;
	UINT8 *Edid;
} EFI_EDID_PROTOCOL;

/* Protocol GUID definitions owned by the driver main translation unit. */
extern const EFI_GUID ghci_efi_loaded_image_protocol_guid;
extern const EFI_GUID ghci_efi_driver_binding_protocol_guid;
extern const EFI_GUID ghci_efi_component_name2_protocol_guid;
extern const EFI_GUID ghci_efi_device_path_protocol_guid;
extern const EFI_GUID ghci_efi_pci_io_protocol_guid;
extern const EFI_GUID ghci_efi_graphics_output_protocol_guid;
extern const EFI_GUID ghci_efi_edid_discovered_protocol_guid;
extern const EFI_GUID ghci_efi_edid_active_protocol_guid;

#endif /* GHCI_GOP_UEFI_H */
